#!/usr/bin/env python3
"""The rover's bridge to the Arduino Due, and the owner of the control mode.

Velocity path (every drive source goes through the same lidar safety check):

    PS5 /joy ─────────> this node ─> /cmd_vel_joy ──┐
    web GUI /rover/joy_gui ─> this node ─> /cmd_vel_gui ─┤
    Nav2 (controller -> velocity_smoother) /cmd_vel_smoothed ─┤
                                                     twist_mux ─> /cmd_vel_mux
                    locks: /rover/lock/estop (255), /rover/lock/manual (50)
                                       Nav2 collision_monitor ─> /cmd_vel_safe ─> this node ─> Arduino 'v'

collision_monitor slows the rover so it never reaches an obstacle within ~1.2 s of travel along the
commanded motion, using the real footprint. Moving away from the obstacle (backing up, turning
away) is never limited, so a blocked rover can always get itself out.

Serial protocol with the Due (one line each, 115200 baud):
    out  v <linear m/s> <angular rad/s>    velocity, 20 Hz
    out  c <0|1|2>                         LED colour: manual / Nav2 / exploring
    out  l <0|1|2>                         headlights OFF / ON / AUTO
    in   e <left ticks> <right ticks>      encoders
    in   h <on 0|1> <ldr raw>              headlight state (optional)
    in   b <volts>                         battery voltage (optional, see firmware/battery_ultrasonic.h)
    in   u <left cm> <right cm>            HC-SR04 ultrasonics, -1 = no echo (optional, same file)
"""

from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.time import Time
from sensor_msgs.msg import Joy, BatteryState, Range
from geometry_msgs.msg import Twist, TransformStamped, PoseStamped
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster, Buffer, TransformListener
from std_msgs.msg import Bool, Empty, String
from vision_msgs.msg import Detection2DArray
from nav2_msgs.msg import CollisionMonitorState
from action_msgs.srv import CancelGoal
from action_msgs.msg import GoalStatus, GoalStatusArray
from rclpy.qos import qos_profile_action_status_default, qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.wait_for_message import wait_for_message
from sensor_msgs.msg import LaserScan
from nav2_msgs.action import Spin
try:  # explore_lite's "finished" message; only there when its workspace is sourced
    from explore_lite_msgs.msg import ExploreStatus
except ImportError:
    ExploreStatus = None

import subprocess
import signal
import serial
import math
import json
import psutil
import os
import time
import ctypes
import threading
from rclpy.executors import ExternalShutdownException
from ament_index_python.packages import get_package_share_directory

PR_SET_PDEATHSIG = 1

# Headlights: the Arduino owns them (MOSFET on pin 45, LDR on A0) and runs AUTO itself, so they
# keep working if this node dies. 'l <0|1|2>' sets OFF / ON / AUTO; it answers 'h <on 0|1> <ldr_raw>'
# about twice a second. Until the firmware has that, the state reports reported=false.
HEADLIGHT_MODES = ('off', 'on', 'auto')

STICK_DEADZONE = 0.05


def explore_preexec():
    # Own session, so killpg reaches the whole explore launch tree, and a SIGTERM
    # from the kernel if this node dies, even by SIGKILL, so explore never outlives it.
    # The kernel ties that signal to the thread that started explore; rclpy.spin runs
    # callbacks on the main thread, so it lasts as long as the node.
    os.setsid()
    try:
        ctypes.CDLL('libc.so.6', use_errno=True).prctl(PR_SET_PDEATHSIG, signal.SIGTERM)
    except OSError:
        pass


class RoverMasterNode(Node):
    def __init__(self):
        super().__init__('rover_master_node')

        # Robot & Serial Parameters
        self.declare_parameter('port', '/dev/ttyACM0')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('wheel_base', 0.81)      # account tire scrub 0.47(base) * 1.861(adjust)
        self.declare_parameter('wheel_radius', 0.127)   # 10 in wheels
        self.declare_parameter('ticks_per_rev', 90)

        # PS5 Controller Parameters
        self.declare_parameter('axis_linear', 1)        # Left stick up/down
        self.declare_parameter('axis_angular', 0)       # Left stick left/right
        self.declare_parameter('modeSwitch_button', 0)  # button X
        self.declare_parameter('speed_linear', 0.8)     # m/s
        self.declare_parameter('speed_angular', 2.0)    # rad/s at full stick (was 3.5 = 200 deg/s: abrupt)
        # Stall guard: commanded to move but the encoders don't count = the motors are pushing against
        # something (or tyres that won't slide in a turn on the spot). That is near stall current on
        # all four motors; held for seconds it trips the battery's protection and the whole rover
        # goes dark (11/12). Cut the command after stall_sec, rest, let it try again.
        self.declare_parameter('stall_guard', True)
        self.declare_parameter('stall_sec', 0.8)        # s of "commanded, not moving" before the cut
        self.declare_parameter('stall_rest_sec', 0.0)   # s of rest; x2, x3 when it stalls again at once
        self.declare_parameter('stall_ticks', 3)        # encoder ticks (both sides together) that count as moving
        self.declare_parameter('pivot_min_speed', 1.3)  # rad/s: slowest turn on the spot in auto (was 1.4)
        self.declare_parameter('headlight_button', -1)  # cycles OFF -> ON -> AUTO; -1 = none (X is the mode switch)
        self.declare_parameter('estop_button', -1)      # PS5 button that latches the stop; -1 = none

        # Safety chain timing
        self.declare_parameter('cmd_timeout_sec', 0.5)  # no /cmd_vel_safe for this long -> stop

        # Battery ('b <volts>' from the Due). Percentage is a straight line between these two;
        # 0/0 leaves it unknown. The GUI warns below battery_low_v.
        self.declare_parameter('battery_empty_v', 0.0)
        self.declare_parameter('battery_full_v', 0.0)
        self.declare_parameter('battery_low_v', 0.0)
        # HC-SR04s: the two numbers of a 'u' line go to /ultrasonic/<name>; '-' or empty = unused
        self.declare_parameter('ultrasonic_names', 'left,right')

        # YOLO detection-based autonomous stop (off until deliberately enabled)
        self.declare_parameter('dry_run', False)
        # dry run only: pretend the rover moves exactly as commanded (no motors, no encoders), so the
        # whole stack can be driven around a made-up room on a bench or a laptop (sim/README.md)
        self.declare_parameter('dry_run_moves', False)
        # rover_autonomy_node is running: it reports how goals end (after its retries) and decides
        # when auto-map is finished, so this node stays quiet about both
        self.declare_parameter('supervised', False)
        self.declare_parameter('guard', 'zones')        # steer = steer_guard_node checks commands before collision_monitor
        self.declare_parameter('turn_zones', True)      # refuse turns on the spot that would swing a corner into something
        self.declare_parameter('slow_zones', True)      # slow down for things ahead (collision_monitor's SlowZone*)
        self.declare_parameter('explorer', 'builtin')   # builtin = rover_autonomy_node picks auto-map targets
        self.declare_parameter('vision_guard_enabled', False)
        self.declare_parameter('vision_detection_timeout_sec', 1.5)
        self.declare_parameter('vision_image_width_px', 640.0)
        self.declare_parameter('vision_zone_min_x', 0.25)
        self.declare_parameter('vision_zone_max_x', 0.75)
        self.declare_parameter('vision_stop_classes', ['person'])
        self.declare_parameter('vision_min_confidence', 0.45)

        self.manual_mode = True
        self.estop = False
        self.prev_buttons = {}  # (source, button index) -> last state, for rising edges
        self.port = self.get_parameter('port').value
        self.baud = self.get_parameter('baudrate').value
        self.wheel_base = self.get_parameter('wheel_base').value
        self.wheel_radius = self.get_parameter('wheel_radius').value
        self.ticks_per_rev = self.get_parameter('ticks_per_rev').value

        # Open Arduino serial only when dry-run is disabled.
        self.dry_run = bool(self.get_parameter('dry_run').value)
        self.ser = None
        if self.dry_run:
            self.get_logger().warn('DRY RUN: Arduino serial connection disabled')
        else:
            try:
                self.ser = serial.Serial(self.port, self.baud, timeout=0.02)
                self.get_logger().info(f"Connected to Arduino Due on {self.port}")
            except serial.SerialException as e:
                self.get_logger().error(f"Failed to open {self.port}: {e}")
                raise e

        # Velocity state
        self.target_vx = 0.0
        self.target_wz = 0.0
        self.safe_cmd = (0.0, 0.0)
        self.safe_at = None
        self.req_cmd = (0.0, 0.0)
        self.req_at = None
        self.teleop_active = {'joy': False, 'gui': False}
        self.cm_state = None          # last CollisionMonitorState
        self.cm_state_at = None

        self.vision_last_frame_at = None
        self.vision_hazard_visible = False
        self.vision_hazard_label = ''
        self.vision_guard_latched = False
        self.vision_latch_reason = ''

        # Odometry Tracking State
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.prev_left_ticks = None
        self.prev_right_ticks = None
        self.prev_odom_time = self.get_clock().now()
        self.odom_count = 0
        self.rx_buf = b''
        self.stall_ref = None      # (left ticks, right ticks, time) when the current push began
        self.stall_until = 0.0
        self.stall_n = 0
        self.stall_way = (0, 0)    # direction of the push being watched
        self.stall_cmd = [0.0, 0.0]
        self.stall_run = 0.0
        self.push_from = None
        self.push_way = (0, 0)
        self.stalls = 0

        # LED Status Tracker (0: Manual/Red, 1: Nav2/Blue, 2: Explore/Green)
        self.current_led_mode = -1

        # Headlights: the mode we want, what the Arduino last reported, and when
        self.headlight_mode = 'auto'
        self.headlight_sent = None
        self.headlight_on = None
        self.headlight_ldr = None
        self.headlight_seen = None

        # ---- drive inputs ----
        self.create_subscription(Joy, '/joy', lambda m: self.joy_callback(m, 'joy'), 10)
        self.create_subscription(Joy, '/rover/joy_gui', lambda m: self.joy_callback(m, 'gui'), 10)
        self.teleop_pubs = {
            'joy': self.create_publisher(Twist, '/cmd_vel_joy', 10),
            'gui': self.create_publisher(Twist, '/cmd_vel_gui', 10),
        }
        self.create_subscription(Twist, '/cmd_vel_mux', self.mux_callback, 10)
        self.create_subscription(Twist, '/cmd_vel_safe', self.safe_callback, 10)
        self.create_subscription(CollisionMonitorState, '/collision_monitor_state', self.cm_callback, 10)
        # guard:=steer: the direction-aware check says what it did with the command
        self.guard_mode = str(self.get_parameter('guard').value)
        self.guard_rule = ''
        self.guard_at = 0.0
        self.create_subscription(String, '/rover/guard', self.guard_callback, 10)
        self.guard_params = self.create_client(SetParameters, '/steer_guard/set_parameters')

        # twist_mux locks: estop blocks everything, manual blocks Nav2 (priority 10) only
        self.estop_lock_pub = self.create_publisher(Bool, '/rover/lock/estop', 10)
        self.manual_lock_pub = self.create_publisher(Bool, '/rover/lock/manual', 10)
        self.create_timer(0.2, self.publish_locks)

        # ---- mode, stop, status ----
        self.create_subscription(Empty, '/rover/stop', self.stop_callback, 10)
        self.create_subscription(Bool, '/rover/estop', self.estop_bool_callback, 10)  # the older GUI's button
        self.create_subscription(Empty, '/rover/resume', self.resume_callback, 10)
        self.create_subscription(String, '/rover/set_mode', self.set_mode_callback, 10)
        self.mode_pub = self.create_publisher(String, '/rover/mode', 10)
        self.safety_pub = self.create_publisher(String, '/rover/safety', 10)
        self.create_timer(1.0, self.publish_mode)
        self.create_timer(0.2, self.publish_safety)
        self.nav_cancel = self.create_client(CancelGoal, '/navigate_to_pose/_action/cancel_goal')
        # How each Nav2 goal ended, for the GUI: reached / can't be reached / cancelled
        self.nav_seen = None  # goal id -> last status; None until the first status message
        self.nav_event_pub = self.create_publisher(String, '/rover/nav_event', 10)
        self.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status',
                                 self.nav_status_callback, qos_profile_action_status_default)

        # ---- camera guard (YOLO) ----
        self.vision_sub = self.create_subscription(
            Detection2DArray, '/camera/detections', self.vision_callback, 10
        )
        self.vision_reset_sub = self.create_subscription(
            Bool, '/rover/vision_guard_reset', self.vision_reset_callback, 10
        )
        self.vision_status_pub = self.create_publisher(String, '/rover/vision_guard_status', 10)
        self.create_timer(0.2, self.publish_vision_status)

        # ---- outputs ----
        self.active_cmd_pub = self.create_publisher(Twist, '/rover/active_cmd_vel', 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.battery_pub = self.create_publisher(BatteryState, '/rover/battery', 10)
        names = [n.strip() for n in str(self.get_parameter('ultrasonic_names').value).split(',')]
        self.us_names = (names + ['', ''])[:2]
        self.range_pubs = {n: self.create_publisher(Range, f'/ultrasonic/{n}', 10)
                           for n in self.us_names if n and n != '-'}

        # Pose on the SLAM map (map -> base_link), for the GUI and anything else that wants it.
        # /odom drifts; this is where the rover really is on the map you see.
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.map_pose_pub = self.create_publisher(PoseStamped, '/rover/pose', 10)
        self.create_timer(0.1, self.publish_map_pose)

        # System Health Publisher & 1 Hz Timer
        self.stats_pub = self.create_publisher(String, '/rover/system_stats', 10)
        self.create_timer(1.0, self.publish_system_stats)

        # Explore-Lite SubProcess Handler
        self.explore_proc = None
        self.explore_sub = self.create_subscription(Bool, '/rover/toggle_explore', self.explore_callback, 10)
        # "slow down near obstacles" switch (GUI settings, or slow_zones:=false at start)
        self.slow_zones = bool(self.get_parameter('slow_zones').value)
        self.cm_params = self.create_client(SetParameters, '/collision_monitor/set_parameters')
        self.create_subscription(Bool, '/rover/slow_zones', self.slow_zones_callback, 10)
        self.turn_zones = bool(self.get_parameter('turn_zones').value)
        self.create_subscription(Bool, '/rover/turn_zones', self.turn_zones_callback, 10)
        self.turn_hold = (0.0, 0)   # (until, direction): a refused turn stays refused this long
        self.explore_status_pub = self.create_publisher(Bool, '/rover/explore_status', 10)
        self.explore_restarting = False
        self.explore_start_pending = False   # restart: start the new pass from the timer thread
        self.create_subscription(String, '/rover/explore_ctl', self.explore_ctl_callback, 10)
        self.create_timer(1.0, self.broadcast_explore_status)
        # explore_lite says when it has nothing left to explore; its process stays alive, so
        # without this the GUI showed auto-map as still running after it had given up
        if ExploreStatus is not None:
            self.create_subscription(ExploreStatus, '/explore/status', self.explore_status_callback,
                                     QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))

        # Headlights, from the web GUI or the PS5
        self.create_subscription(String, '/rover/headlights/cmd', self.headlight_callback, 10)
        self.headlight_pub = self.create_publisher(String, '/rover/headlights/state', 10)
        self.create_timer(1.0, self.publish_headlights)

        # Main loop timer (20 Hz / 50 ms)
        self.create_timer(0.05, self.control_and_serial_loop)

    # ------------------------------------------------------------------ drive inputs

    def rising(self, source, msg, idx):
        if idx < 0 or idx >= len(msg.buttons):
            return False
        key = (source, idx)
        pressed = msg.buttons[idx] == 1
        was = self.prev_buttons.get(key, False)
        self.prev_buttons[key] = pressed
        return pressed and not was

    def joy_callback(self, msg: Joy, source: str):
        """PS5 (/joy) and web GUI (/rover/joy_gui) sticks. Each has its own button-edge memory and its
        own twist_mux input, so the two never fight: whichever stick is moving drives."""
        if self.rising(source, msg, self.get_parameter('modeSwitch_button').value):
            self.set_manual(not self.manual_mode)
        if self.rising(source, msg, self.get_parameter('headlight_button').value):
            i = HEADLIGHT_MODES.index(self.headlight_mode)
            self.headlight_mode = HEADLIGHT_MODES[(i + 1) % len(HEADLIGHT_MODES)]
            self.get_logger().info(f"Headlights: {self.headlight_mode.upper()}")
            self.publish_headlights()
        if self.rising(source, msg, self.get_parameter('estop_button').value):
            self.trigger_estop(f'{source} stop button')

        axis_lin = self.get_parameter('axis_linear').value
        axis_ang = self.get_parameter('axis_angular').value
        if len(msg.axes) <= max(axis_lin, axis_ang):
            return
        lin, ang = msg.axes[axis_lin], msg.axes[axis_ang]
        moving = abs(lin) > STICK_DEADZONE or abs(ang) > STICK_DEADZONE
        was_moving = self.teleop_active[source]
        self.teleop_active[source] = moving and self.manual_mode
        # Only a stick that is being moved publishes (plus one zero on release). An idle PS5 sends
        # zeros at 20 Hz; forwarding those would hold twist_mux on the joystick and lock out the GUI.
        if not self.manual_mode or not (moving or was_moving):
            return
        t = Twist()
        if moving:
            t.linear.x = float(lin * self.get_parameter('speed_linear').value)
            t.angular.z = float(ang * self.get_parameter('speed_angular').value)
        self.teleop_pubs[source].publish(t)

    def mux_callback(self, msg: Twist):
        self.req_cmd = (msg.linear.x, msg.angular.z)
        self.req_at = time.monotonic()

    def safe_callback(self, msg: Twist):
        self.safe_cmd = (msg.linear.x, msg.angular.z)
        self.safe_at = time.monotonic()

    def guard_callback(self, msg: String):
        try:
            self.guard_rule = str(json.loads(msg.data).get('rule', ''))
            self.guard_at = time.monotonic()
        except ValueError:
            pass

    def guard_limits(self):
        """'' or what steer_guard_node is doing to the command right now (slow, steer, stop, no_scan)."""
        if time.monotonic() - self.guard_at < 1.0 and self.guard_rule in ('slow', 'ease', 'steer', 'stop', 'no_scan'):
            return self.guard_rule
        return ''

    def cm_callback(self, msg: CollisionMonitorState):
        self.cm_state = msg
        self.cm_state_at = time.monotonic()

    def publish_locks(self):
        self.estop_lock_pub.publish(Bool(data=self.estop))
        self.manual_lock_pub.publish(Bool(data=self.manual_mode))

    # ------------------------------------------------------------------ mode and stop

    def set_manual(self, manual: bool):
        if manual == self.manual_mode:
            return
        self.manual_mode = manual
        if manual:
            # a person took over: drop the goal and exploring, so going back to auto later
            # doesn't suddenly resume an old goal
            self.cancel_nav_goals()
            self.stop_explore()
            self.broadcast_explore_status()
        self.teleop_active = {k: False for k in self.teleop_active}
        self.get_logger().info(f"Switched control mode to: {'MANUAL' if manual else 'NAV2 / AUTO'}")
        self.publish_locks()
        self.publish_mode()

    def set_mode_callback(self, msg: String):
        want = msg.data.strip().lower()
        if want == 'toggle':
            self.set_manual(not self.manual_mode)
        elif want in ('manual', 'auto'):
            if want == 'auto' and self.estop:
                self.get_logger().warn('Auto refused: stopped. Resume first.')
                return
            self.set_manual(want == 'manual')
        else:
            self.get_logger().warn(f"Ignoring mode {msg.data!r} (use manual, auto or toggle)")

    def nav_status_callback(self, msg: GoalStatusArray):
        first = self.nav_seen is None
        seen = self.nav_seen or {}
        for st in msg.status_list:
            gid = bytes(st.goal_info.goal_id.uuid).hex()
            before = seen.get(gid)
            seen[gid] = st.status
            if first or before == st.status:
                continue  # goals from before this node started, or nothing new
            exploring = self.explore_proc is not None and self.explore_proc.poll() is None
            if exploring or self.get_parameter('supervised').value:
                continue  # explore_lite gives up on frontiers all the time; that's not news
            event = {GoalStatus.STATUS_SUCCEEDED: 'reached',
                     GoalStatus.STATUS_ABORTED: 'unreachable',
                     GoalStatus.STATUS_CANCELED: 'canceled'}.get(st.status)
            if event:
                if event == 'unreachable':
                    self.get_logger().warn('Goal could not be reached (Nav2 gave up after its recoveries)')
                self.nav_event_pub.publish(String(data=json.dumps({'event': event, 'at': time.time()})))
        # forget finished goals Nav2 no longer lists
        live = {bytes(st.goal_info.goal_id.uuid).hex() for st in msg.status_list}
        self.nav_seen = {k: v for k, v in seen.items() if k in live}

    def cancel_nav_goals(self):
        # zero goal id + zero stamp = cancel every goal on navigate_to_pose
        if self.nav_cancel.service_is_ready():
            self.nav_cancel.call_async(CancelGoal.Request())

    def trigger_estop(self, why):
        self.get_logger().warn(f"STOP ({why}): latched, exploration off, goals cancelled, MANUAL")
        self.estop = True
        self.stop_explore()
        self.cancel_nav_goals()
        self.set_manual(True)
        self.target_vx = 0.0
        self.target_wz = 0.0
        self.publish_locks()
        self.broadcast_explore_status()
        self.publish_mode()

    def stop_callback(self, msg: Empty):
        self.trigger_estop('/rover/stop')

    def estop_bool_callback(self, msg: Bool):
        if msg.data:
            self.trigger_estop('/rover/estop')

    def resume_callback(self, msg: Empty):
        if self.estop:
            self.get_logger().info("Resumed: stop released (still MANUAL)")
        self.estop = False
        self.publish_locks()
        self.publish_mode()

    def slow_zones_callback(self, msg: Bool):
        """Switch collision_monitor's two slow-down zones on or off while running. The stop strip
        and the turn zones are not touched: the rover still stops short, it just doesn't slow first."""
        if self.guard_mode == 'steer':
            return self.set_guard('slow_down', bool(msg.data), 'slow_zones', 'Slow down near obstacles')
        self.set_zones(('SlowZone', 'SlowZoneNear'), bool(msg.data), 'slow_zones', 'Slow down near obstacles')

    def turn_zones_callback(self, msg: Bool):
        """Switch the four corner-sweep zones (turning on the spot next to something). Off = it
        turns wherever it is asked to, and a corner can touch what is within ~15 cm of its sides."""
        if self.guard_mode == 'steer':
            return self.set_guard('check_turns', bool(msg.data), 'turn_zones', 'Block turns near obstacles')
        self.set_zones(('TurnLeftSide', 'TurnRightSide', 'TurnFront', 'TurnRear'), bool(msg.data),
                       'turn_zones', 'Block turns near obstacles')

    def set_guard(self, name, on, attr, label):
        """The same two GUI switches with guard:=steer: they are parameters of steer_guard_node."""
        if not self.guard_params.service_is_ready():
            self.get_logger().warn(f'{label}: the steer guard is not up yet')
            return
        req = SetParameters.Request(parameters=[
            Parameter(name=name, value=ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=on))])

        def done(future):
            try:
                ok = all(r.successful for r in future.result().results)
            except Exception:
                ok = False
            if ok:
                setattr(self, attr, on)
                self.get_logger().info(f'{label}: {"on" if on else "off"}')
            else:
                self.get_logger().warn(f'{label}: the steer guard refused the change')
        self.guard_params.call_async(req).add_done_callback(done)

    def set_zones(self, zones, on, attr, label):
        if not self.cm_params.service_is_ready():
            self.get_logger().warn(f'{label}: collision_monitor is not up yet')
            return
        req = SetParameters.Request(parameters=[
            Parameter(name=f'{zone}.enabled', value=ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=on))
            for zone in zones])

        def done(future):
            try:
                ok = all(r.successful for r in future.result().results)
            except Exception:
                ok = False
            if ok:
                setattr(self, attr, on)
                self.get_logger().info(f'{label}: {"on" if on else "off"}')
            else:
                self.get_logger().warn(f'{label}: collision_monitor refused the change')
        self.cm_params.call_async(req).add_done_callback(done)

    def publish_mode(self):
        self.mode_pub.publish(String(data="manual" if self.manual_mode else "auto"))

    def publish_safety(self):
        """What is holding the rover back, for the GUI: the stop latch, or collision_monitor
        cutting a command because something is in the way."""
        now = time.monotonic()
        req_fresh = self.req_at is not None and now - self.req_at < 0.5
        rv, rw = self.req_cmd if req_fresh else (0.0, 0.0)
        sv, sw = self.safe_cmd if self.safe_at is not None and now - self.safe_at < 0.5 else (0.0, 0.0)
        asked = math.hypot(rv, rw * 0.3)
        got = math.hypot(sv, sw * 0.3)
        action = self.cm_state.action_type if self.cm_state is not None else 0
        polygon = self.cm_state.polygon_name if self.cm_state is not None else ''
        limited = action != CollisionMonitorState.DO_NOTHING and asked > 0.02
        guard = self.guard_limits()
        if guard and asked > 0.02:
            limited = True
            polygon = {'stop': 'path blocked', 'steer': 'steering clear', 'ease': 'steering clear',
                       'slow': 'slowing', 'no_scan': 'invalid source'}[guard]
        blocked = limited and got < 0.25 * asked
        self.safety_pub.publish(String(data=json.dumps({
            'estop': self.estop,
            'blocked': blocked,                  # asked to move, collision_monitor won't let it
            'slowed': limited and not blocked,
            'polygon': polygon,
            # broken = someone is driving (twist_mux has a command) but nothing comes out of
            # collision_monitor. Idle, nothing flows anywhere, and that's fine.
            'chain_ok': not (asked > 0.02 and (self.safe_at is None or now - self.safe_at > 0.5)),
            'mode': 'manual' if self.manual_mode else 'auto',
            'stalled': time.monotonic() < self.stall_until,   # motors resting after pushing without moving
            'stalls': self.stalls,
            'slow_zones': self.slow_zones,
            'turn_zones': self.turn_zones,
            'stall_run': self.stall_run,         # metres rolled in that push before the wheels stopped
            'stall_cmd': self.stall_cmd,         # what was asked when the last stall was cut
        })))

    # ------------------------------------------------------------------ camera guard (YOLO)

    def vision_is_fresh(self):
        if self.vision_last_frame_at is None:
            return False
        age = time.monotonic() - self.vision_last_frame_at
        return age <= float(self.get_parameter('vision_detection_timeout_sec').value)

    def latch_vision_guard(self, reason):
        if not self.vision_guard_latched:
            self.vision_guard_latched = True
            self.vision_latch_reason = reason
            self.get_logger().warn(f'Vision guard latched: {reason}')

    def vision_callback(self, msg: Detection2DArray):
        self.vision_last_frame_at = time.monotonic()
        width = max(1.0, float(self.get_parameter('vision_image_width_px').value))
        zone_min = float(self.get_parameter('vision_zone_min_x').value) * width
        zone_max = float(self.get_parameter('vision_zone_max_x').value) * width
        classes = {str(x).strip().lower() for x in self.get_parameter('vision_stop_classes').value}
        threshold = float(self.get_parameter('vision_min_confidence').value)

        visible_label = ''
        for detection in msg.detections:
            for result in detection.results:
                label = str(result.hypothesis.class_id).strip().lower()
                score = float(result.hypothesis.score)
                center_x = float(detection.bbox.center.position.x)
                if label in classes and score >= threshold and zone_min <= center_x <= zone_max:
                    visible_label = label
                    break
            if visible_label:
                break

        self.vision_hazard_visible = bool(visible_label)
        self.vision_hazard_label = visible_label
        if self.vision_hazard_visible:
            self.latch_vision_guard(f'{visible_label} detected in central camera region')

    def vision_reset_callback(self, msg: Bool):
        if not msg.data:
            return
        if not self.manual_mode:
            self.get_logger().warn('Vision guard reset rejected: switch to manual mode first')
            return
        if not self.vision_is_fresh() or self.vision_hazard_visible:
            self.get_logger().warn('Vision guard reset rejected: fresh, hazard-free camera data required')
            return
        if any(self.teleop_active.values()):
            self.get_logger().warn('Vision guard reset rejected: joystick must be neutral')
            return
        self.vision_guard_latched = False
        self.vision_latch_reason = ''
        self.get_logger().info('Vision guard cleared by operator')

    def vision_blocks_autonomous(self):
        if not bool(self.get_parameter('vision_guard_enabled').value) or self.manual_mode:
            return False
        if not self.vision_is_fresh():
            self.latch_vision_guard('camera detections missing or stale')
        elif self.vision_hazard_visible:
            self.latch_vision_guard('configured object in central camera region')
        return self.vision_guard_latched

    def publish_vision_status(self):
        fresh = self.vision_is_fresh()
        enabled = bool(self.get_parameter('vision_guard_enabled').value)
        blocking_auto = enabled and not self.manual_mode and (
            self.vision_guard_latched or not fresh or self.vision_hazard_visible
        )
        if not enabled:
            state = 'MONITOR_ONLY'
        elif blocking_auto:
            state = 'AUTO_BLOCKED'
        elif self.vision_guard_latched:
            state = 'LATCHED_MANUAL_OVERRIDE'
        elif not fresh:
            state = 'CAMERA_OFFLINE_MANUAL'
        elif self.vision_hazard_visible:
            state = 'HAZARD_VISIBLE_MANUAL'
        else:
            state = 'CLEAR'
        msg = String()
        msg.data = json.dumps({
            'state': state,
            'enabled': enabled,
            'control_mode': 'MANUAL' if self.manual_mode else 'AUTO',
            'camera_fresh': fresh,
            'hazard_visible': self.vision_hazard_visible if fresh else None,
            'hazard_class': self.vision_hazard_label if fresh else None,
            'latched': self.vision_guard_latched,
            'latch_reason': self.vision_latch_reason,
            'blocking_autonomous': blocking_auto
        })
        self.vision_status_pub.publish(msg)

    # ------------------------------------------------------------------ explore

    def explore_callback(self, msg: Bool):
        should_run = msg.data

        if should_run:
            if self.estop:
                self.get_logger().warn('Explore refused: stopped. Resume first.')
            elif self.explore_proc is None or self.explore_proc.poll() is not None:
                # auto-map means auto: in manual it would pick a target and sit there, because
                # Nav2 can't drive (the GUI sends "auto" too, but on another topic, so it may
                # arrive after this)
                self.set_manual(False)
                self.start_explore()
        else:
            if self.explore_proc and self.explore_proc.poll() is None:
                self.get_logger().info("Terminating Explore-Lite process group...")
            self.stop_explore()

        self.broadcast_explore_status()

    def start_explore(self):
        # Our tuned params from this repo, and real time: explore_lite's own launch file
        # loads its stock params.yaml and defaults to use_sim_time:=true
        if self.get_parameter('supervised').value and str(self.get_parameter('explorer').value) == 'builtin':
            # rover_autonomy_node picks the targets. Until 11/12 explore_lite was started here as
            # well, and the two cancelled each other's goals every 10 s: the rover set off for one
            # edge, got sent to another with no route, and sat there. A stand-in process keeps the
            # rest of this node (status, LED, stop) working the same way.
            self.get_logger().info('Auto-map on (the supervisor picks the targets)')
            self.explore_proc = subprocess.Popen(['sleep', 'infinity'], preexec_fn=explore_preexec)
            return
        params = os.path.join(get_package_share_directory('rover_bringup'), 'config', 'explore_params.yaml')
        self.get_logger().info(f"Starting Explore-Lite ({params})...")
        self.explore_proc = subprocess.Popen(
            ["ros2", "run", "explore_lite", "explore", "--ros-args",
             "-r", "__node:=explore_node", "--params-file", params, "-p", "use_sim_time:=false"],
            preexec_fn=explore_preexec
        )

    def explore_ctl_callback(self, msg: String):
        """'restart' from rover_autonomy_node: another auto-map pass. explore_lite never forgets a
        target it failed on once; a fresh process starts with a clean list."""
        if msg.data.strip() != 'restart' or self.explore_restarting:
            return
        if self.explore_proc is None or self.explore_proc.poll() is not None or self.manual_mode or self.estop:
            return
        self.explore_restarting = True
        self.get_logger().info('Auto-map: next pass (restarting Explore-Lite)')

        def run():
            try:
                self.stop_explore(wait=True, grace=4.0)   # gone before the new one starts: as it
                # exits it cancels every Nav2 goal. Start the new pass from the control loop, not
                # this short-lived thread: PDEATHSIG would kill explore when this thread ends.
                self.explore_start_pending = True
            finally:
                self.explore_restarting = False
        threading.Thread(target=run, daemon=True).start()

    def explore_status_callback(self, msg):
        running = self.explore_proc is not None and self.explore_proc.poll() is None
        if self.get_parameter('supervised').value:
            return  # rover_autonomy_node checks the map and decides: another pass, or done
        if running and msg.status == ExploreStatus.EXPLORATION_COMPLETE:
            self.get_logger().info('Auto-map finished: no unexplored edge left that it can reach')
            self.stop_explore()
            self.cancel_nav_goals()
            self.broadcast_explore_status()
            self.nav_event_pub.publish(String(data=json.dumps({'event': 'explored', 'at': time.time()})))

    def stop_explore(self, wait=False, grace=5.0):
        # SIGTERM explore's process group, then SIGKILL it if it is still there after
        # `grace` seconds. Without `wait` the escalation runs on a thread, so the
        # executor isn't blocked. Either way the process is reaped (no zombie).
        proc, self.explore_proc = self.explore_proc, None
        if proc is None or proc.poll() is not None:
            return
        try:
            os.killpg(proc.pid, signal.SIGTERM)  # pgid == pid: explore_preexec called setsid
        except ProcessLookupError:
            return

        def reap():
            try:
                proc.wait(grace)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(proc.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                proc.wait()

        if wait:
            reap()
        else:
            threading.Thread(target=reap, daemon=True).start()

    def broadcast_explore_status(self):
        is_running = self.explore_restarting or (self.explore_proc is not None and self.explore_proc.poll() is None)
        self.explore_status_pub.publish(Bool(data=is_running))

    # ------------------------------------------------------------------ headlights

    def headlight_callback(self, msg: String):
        mode = msg.data.strip().lower()
        if mode not in HEADLIGHT_MODES:
            self.get_logger().warn(f"Ignoring headlight mode {msg.data!r} (use off, on or auto)")
            return
        self.headlight_mode = mode
        self.publish_headlights()

    def publish_headlights(self):
        now = self.get_clock().now()
        reported = self.headlight_seen is not None and (now - self.headlight_seen).nanoseconds / 1e9 < 3.0
        self.headlight_pub.publish(String(data=json.dumps({
            'mode': self.headlight_mode,
            'reported': reported,
            'on': self.headlight_on if reported else None,
            'ldr': self.headlight_ldr if reported else None,
        })))

    # ------------------------------------------------------------------ map pose, stats

    def publish_map_pose(self):
        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_link', Time(), timeout=Duration(seconds=0.0))
        except Exception:
            return  # SLAM not up yet
        p = PoseStamped()
        p.header = tf.header
        p.pose.position.x = tf.transform.translation.x
        p.pose.position.y = tf.transform.translation.y
        p.pose.orientation = tf.transform.rotation
        self.map_pose_pub.publish(p)

    def publish_system_stats(self):
        # 1. Per-Core CPU & System Memory
        cpu_cores = psutil.cpu_percent(interval=None, percpu=True)
        cpu_avg = round(sum(cpu_cores) / len(cpu_cores), 1) if cpu_cores else 0.0
        vm = psutil.virtual_memory()

        # 2. SoC Temperature
        try:
            with open('/sys/class/thermal/thermal_zone0/temp', 'r') as f:
                temp_c = round(float(f.read().strip()) / 1000.0, 1)
        except Exception:
            temp_c = 0.0

        # 3. Load Average & Uptime
        load_avg = [round(x, 2) for x in os.getloadavg()]
        uptime_sec = int(time.time() - psutil.boot_time())
        hrs, rem = divmod(uptime_sec, 3600)
        mins, secs = divmod(rem, 60)
        uptime_str = f"{hrs:02d}:{mins:02d}:{secs:02d}"

        # 4. Process Listing for Main Tab (Top 8 by CPU). Walking /proc for every process is the
        # most expensive thing this node does, so it is done every 3rd second and reused in between.
        self.stats_tick = getattr(self, 'stats_tick', -1) + 1
        if self.stats_tick % 3 == 0 or not hasattr(self, 'proc_cache'):
            proc_list = []
            try:
                for p in psutil.process_iter(['pid', 'username', 'cpu_percent', 'memory_percent', 'name', 'io_counters']):
                    proc_list.append(p.info)
            except Exception:
                pass
            self.proc_cache = proc_list
        proc_list = self.proc_cache

        top_procs = sorted(proc_list, key=lambda x: x.get('cpu_percent') or 0.0, reverse=True)[:8]
        clean_procs = []
        for p in top_procs:
            clean_procs.append({
                'pid': p.get('pid', 0),
                'user': (p.get('username') or 'root')[:8],
                'cpu': round(p.get('cpu_percent') or 0.0, 1),
                'mem': round(p.get('memory_percent') or 0.0, 1),
                'cmd': (p.get('name') or 'unknown')[:20]
            })

        top_io = []
        for p in proc_list:
            io = p.get('io_counters')
            if io:
                top_io.append({
                    'pid': p.get('pid', 0),
                    'user': (p.get('username') or 'root')[:8],
                    'read_mb': round(io.read_bytes / (1024 * 1024), 1),
                    'write_mb': round(io.write_bytes / (1024 * 1024), 1),
                    'cmd': (p.get('name') or 'unknown')[:20]
                })
        clean_io = sorted(top_io, key=lambda x: (x['read_mb'] + x['write_mb']), reverse=True)[:8]

        payload = {
            'cpu_avg': cpu_avg,
            'cores': cpu_cores,
            'mem_used': round(vm.used / (1024 * 1024)),
            'mem_total': round(vm.total / (1024 * 1024)),
            'mem_percent': vm.percent,
            'temp': temp_c,
            'load': load_avg,
            'uptime': uptime_str,
            'tasks': len(proc_list),
            'odom_hz': self.odom_count,   # encoder lines from the Due in the last second
            'procs': clean_procs,
            'io_procs': clean_io
        }
        self.odom_count = 0
        self.stats_pub.publish(String(data=json.dumps(payload)))

    # ------------------------------------------------------------------ main loop

    def stall_guard(self, vx, wz):
        """-> the command, or (0, 0) while a stalled rover rests. Real motors only (no dry run)."""
        if self.ser is None or self.prev_left_ticks is None or not self.get_parameter('stall_guard').value:
            return vx, wz
        now = time.monotonic()
        # Manual: the driver sees and hears the rover, and a rest here made it ignore the stick
        # (11/12: reversing off an obstacle was cut for 1.5 s). A new direction (forward <-> back,
        # left <-> right) is a new attempt too: it ends the rest instead of waiting it out.
        way = ((vx > 0.08) - (vx < -0.08), 0)
        if self.manual_mode or (way != self.stall_way and way != (0, 0)):
            self.stall_until = 0.0
            self.stall_ref = None
            if way != (0, 0):
                self.stall_way = way
            if self.manual_mode:
                return vx, wz
        if now < self.stall_until:
            return 0.0, 0.0
        # Only straight-ish pushes are watched, and nothing is cut any more (stall_rest_sec 0).
        # Until 11/12 16:25 a stall rested the motors 1.5-4.5 s, turns on the spot included: a turn
        # that was slow to break away (tyre scrub) got cut, rested, cut again, and the rover sat
        # there "adjusting". The stall is still reported, so rover_autonomy_node can treat it as a bump.
        if abs(vx) < 0.15:
            self.stall_ref = None
            self.push_from = None
            return vx, wz
        ticks = (self.prev_left_ticks, self.prev_right_ticks)
        if self.push_from is None or way != self.push_way:
            self.push_from, self.push_way = ticks, way      # where this push began
        if self.stall_ref is None:
            self.stall_ref = (ticks[0], ticks[1], now)
            return vx, wz
        moved = abs(ticks[0] - self.stall_ref[0]) + abs(ticks[1] - self.stall_ref[1])
        if moved >= int(self.get_parameter('stall_ticks').value):
            self.stall_ref = (ticks[0], ticks[1], now)
            self.stall_n = 0
            return vx, wz
        if now - self.stall_ref[2] > float(self.get_parameter('stall_sec').value):
            self.stall_n = min(self.stall_n + 1, 3)
            self.stalls += 1
            self.stall_cmd = [round(vx, 2), round(wz, 2)]
            # how far the wheels got in this push before they stopped: ~0 = the motors never
            # started (not an obstacle), more = it was rolling and ran into something
            per_tick = 2.0 * math.pi * float(self.get_parameter('wheel_radius').value) / float(self.get_parameter('ticks_per_rev').value)
            self.stall_run = round((abs(ticks[0] - self.push_from[0]) + abs(ticks[1] - self.push_from[1])) / 2.0 * per_tick, 2)
            self.push_from = None
            self.stall_until = now + float(self.get_parameter('stall_rest_sec').value) * self.stall_n
            self.stall_ref = None
            self.get_logger().warn(f'wheels not moving (asked {vx:.2f} m/s, {wz:.2f} rad/s, rolled {self.stall_run:.2f} m first)',
                                   throttle_duration_sec=2.0)
            return (0.0, 0.0) if self.stall_until > now else (vx, wz)
        return vx, wz

    def write(self, line):
        if self.ser is not None and self.ser.is_open:
            try:
                self.ser.write(line.encode('utf-8'))
            except (OSError, serial.SerialException) as e:   # Due unplugged / re-enumerated: keep running
                self.get_logger().error(f'serial write failed: {e}', throttle_duration_sec=2.0)

    def control_and_serial_loop(self):
        if self.explore_start_pending:
            self.explore_start_pending = False
            if not self.manual_mode and not self.estop:
                self.start_explore()
        # Evaluate Active Operational State
        if self.explore_proc is not None and self.explore_proc.poll() is None:
            active_mode = 2  # Green: Explore-Lite Running
        elif not self.manual_mode:
            active_mode = 1  # Blue: Nav2 Autonomous Navigation
        else:
            active_mode = 0  # Red: Manual Teleoperation

        if active_mode != self.current_led_mode:
            self.current_led_mode = active_mode
            self.write(f"c {self.current_led_mode}\n")

        # Headlight mode: on a change, and once at start in case the Arduino kept an older one
        if self.headlight_mode != self.headlight_sent:
            self.headlight_sent = self.headlight_mode
            self.write(f"l {HEADLIGHT_MODES.index(self.headlight_mode)}\n")

        # The only command that reaches the motors is collision_monitor's output. Nothing fresh
        # (stack still starting, or something in the chain died) means stop.
        timeout = float(self.get_parameter('cmd_timeout_sec').value)
        if self.safe_at is not None and time.monotonic() - self.safe_at < timeout:
            vx, wz = self.safe_cmd
        else:
            vx, wz = 0.0, 0.0

        # Open-loop skid-steer scrub breakaway compensation, for Nav2's slow pivots only
        # (a skid-steer has to drag its tyres sideways to pivot; asked to turn too slowly it just
        # hums). Until 11/11 this raised EVERY slow turn to 1.4 rad/s (80 deg/s), which made auto
        # turns abrupt and overshoot, and worse: when collision_monitor slowed a turn because a
        # corner was about to hit something, this sped it right back up. Now: the floor is the
        # pivot_min_speed parameter (try 0.9-1.4, settable live with ros2 param set), and a turn
        # that collision_monitor is limiting is never sped up.
        if not self.manual_mode and abs(vx) < 0.05:
            min_scrub = float(self.get_parameter('pivot_min_speed').value)
            limited = ((self.cm_state is not None
                        and self.cm_state.action_type != CollisionMonitorState.DO_NOTHING)
                       or self.guard_limits() in ('slow', 'stop', 'no_scan'))
            # only true jitter is dropped. This was 0.20, and the path follower starts every pivot
            # by asking for a small speed (its acceleration limit x 0.1 s) and raises it as the
            # rover speeds up: with exactly 0.20 asked, this zeroed it, the rover never started,
            # and the follower kept asking 0.20 for ever (measured 11/11 22:21).
            if abs(wz) < 0.05:
                wz = 0.0
            elif abs(wz) < min_scrub and not limited:
                wz = math.copysign(min_scrub, wz)

        # A turn on the spot that collision_monitor refuses stays refused for 0.7 s. Its verdict
        # flips with every scan when the points in a corner zone hover around the limit (3), and
        # the motors got on-off-on-off: the stutter next to walls. Now it is one clean "no" until
        # the stick is let go, turned the other way, or the zone has been clear for 0.7 s.
        now = time.monotonic()
        req_w = self.req_cmd[1] if self.req_at is not None and now - self.req_at < 0.5 else 0.0
        way = (req_w > 0.05) - (req_w < -0.05)
        if (self.cm_state is not None and self.cm_state.action_type == CollisionMonitorState.STOP
                and self.cm_state.polygon_name.startswith('Turn') and way != 0
                and self.cm_state_at is not None and now - self.cm_state_at < 0.5):
            self.turn_hold = (now + 0.7, way)
        if now < self.turn_hold[0]:
            if way == self.turn_hold[1] and abs(vx) < 0.05:
                wz = 0.0
            elif way != self.turn_hold[1]:
                self.turn_hold = (0.0, 0)

        if self.estop or self.vision_blocks_autonomous():
            vx, wz = 0.0, 0.0

        vx, wz = self.stall_guard(vx, wz)

        self.target_vx, self.target_wz = vx, wz

        active_twist = Twist()
        active_twist.linear.x = float(vx)
        active_twist.angular.z = float(wz)
        self.active_cmd_pub.publish(active_twist)

        self.write(f"v {vx:.3f} {wz:.3f}\n")

        # dry run: no Arduino, so no encoders. Publish a rover standing still, so SLAM, Nav2 and
        # collision_monitor come up and the whole chain can be tested on the bench.
        if self.ser is None:
            if self.get_parameter('dry_run_moves').value:
                self.simulate_motion(vx, wz)
            else:
                self.update_odometry(0, 0)

        # Read telemetry from the Arduino Due. Everything waiting is read in ONE call and split into
        # lines here. (Until 11/12 this was readline(), which asks the operating system for one
        # byte at a time: thousands of calls a second, a good part of this node's ~65 % CPU.)
        # Encoder lines carry running totals, so only the newest one of the batch is needed: the
        # odometry comes out the same, published once per loop (20 Hz) instead of once per line.
        lines = []
        if self.ser is not None and self.ser.is_open:
            try:
                waiting = self.ser.in_waiting
                if waiting:
                    self.rx_buf += self.ser.read(waiting)
                    *done, self.rx_buf = self.rx_buf.split(b'\n')
                    lines = done
                    if len(self.rx_buf) > 4096:
                        self.rx_buf = b''      # noise without line ends: don't grow for ever
            except (OSError, serial.SerialException):
                lines = []
        newest_encoders = None
        for raw in lines:
            try:
                line = raw.decode('utf-8').strip()
                if not line:
                    continue
                parts = line.split()
                if len(parts) == 3 and parts[0] == 'e':
                    newest_encoders = (int(parts[1]), int(parts[2]))
                    self.odom_count += 1
                elif len(parts) == 3 and parts[0] == 'h':
                    self.headlight_on = parts[1] == '1'
                    self.headlight_ldr = int(parts[2])
                    self.headlight_seen = self.get_clock().now()
                elif len(parts) == 2 and parts[0] == 'b':
                    self.publish_battery(float(parts[1]))
                elif len(parts) == 3 and parts[0] == 'u':
                    for name, cm in zip(self.us_names, parts[1:]):
                        if name in self.range_pubs:
                            self.publish_range(name, float(cm))
            except (ValueError, UnicodeDecodeError):
                continue
        if newest_encoders is not None:
            self.update_odometry(*newest_encoders)

    def simulate_motion(self, vx, wz, dt=0.05):
        """dry_run_moves: the rover goes exactly where it is told (no slip, no scrub)."""
        self.x += vx * dt * math.cos(self.theta + wz * dt / 2.0)
        self.y += vx * dt * math.sin(self.theta + wz * dt / 2.0)
        self.theta += wz * dt
        now = self.get_clock().now()
        qz, qw = math.sin(self.theta / 2.0), math.cos(self.theta / 2.0)
        t = TransformStamped()
        t.header.stamp = now.to_msg()
        t.header.frame_id, t.child_frame_id = 'odom', 'base_link'
        t.transform.translation.x, t.transform.translation.y = self.x, self.y
        t.transform.rotation.z, t.transform.rotation.w = qz, qw
        self.tf_broadcaster.sendTransform(t)
        odom = Odometry()
        odom.header = t.header
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x, odom.pose.pose.position.y = self.x, self.y
        odom.pose.pose.orientation.z, odom.pose.pose.orientation.w = qz, qw
        odom.twist.twist.linear.x, odom.twist.twist.angular.z = float(vx), float(wz)
        self.odom_pub.publish(odom)

    def publish_battery(self, volts):
        b = BatteryState()
        b.header.stamp = self.get_clock().now().to_msg()
        b.voltage = volts
        b.present = True
        empty = float(self.get_parameter('battery_empty_v').value)
        full = float(self.get_parameter('battery_full_v').value)
        b.percentage = (min(1.0, max(0.0, (volts - empty) / (full - empty)))
                        if full > empty > 0 else float('nan'))
        b.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
        self.battery_pub.publish(b)

    def publish_range(self, side, cm):
        r = Range()
        r.header.stamp = self.get_clock().now().to_msg()
        r.header.frame_id = f'ultrasonic_{side}'
        r.radiation_type = Range.ULTRASOUND
        r.field_of_view = math.radians(15.0)
        r.min_range = 0.03
        r.max_range = 4.0
        # no echo: nothing within range. collision_monitor ignores ranges at max_range
        r.range = cm / 100.0 if cm > 0 else float('inf')
        self.range_pubs[side].publish(r)

    def update_odometry(self, left_ticks, right_ticks):
        current_time = self.get_clock().now()

        if self.prev_left_ticks is None:
            self.prev_left_ticks = left_ticks
            self.prev_right_ticks = right_ticks
            self.prev_odom_time = current_time
            return

        dt = (current_time - self.prev_odom_time).nanoseconds / 1e9
        if dt <= 0:
            return

        d_left_ticks = (left_ticks - self.prev_left_ticks)
        d_right_ticks = (right_ticks - self.prev_right_ticks)

        d_left = (d_left_ticks / float(self.ticks_per_rev)) * (2.0 * math.pi * self.wheel_radius)
        d_right = (d_right_ticks / float(self.ticks_per_rev)) * (2.0 * math.pi * self.wheel_radius)

        self.prev_left_ticks = left_ticks
        self.prev_right_ticks = right_ticks
        self.prev_odom_time = current_time

        d_dist = (d_right + d_left) / 2.0
        d_theta = (d_right - d_left) / self.wheel_base

        if d_dist != 0.0:
            self.x += d_dist * math.cos(self.theta + (d_theta / 2.0))
            self.y += d_dist * math.sin(self.theta + (d_theta / 2.0))
        self.theta += d_theta

        qz = math.sin(self.theta / 2.0)
        qw = math.cos(self.theta / 2.0)

        # Broadcast odom -> base_link Transform
        t = TransformStamped()
        t.header.stamp = current_time.to_msg()
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = 0.0
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(t)

        # Publish /odom topic
        odom = Odometry()
        odom.header.stamp = current_time.to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = d_dist / dt
        odom.twist.twist.angular.z = d_theta / dt
        self.odom_pub.publish(odom)


# ---------------------------------------------------------------------- turn away (recovery)

CHASSIS_HALF_LEN = 0.33    # m, base_link to the front/rear edge
CHASSIS_HALF_WID = 0.292   # m, base_link to the outside of the wheels


def pick_turn(angle_min, angle_increment, ranges, reach=0.6):
    """Which way to turn to get away from the nearest obstacle: +1 left, -1 right, 0 don't.

    For each side of the rover (left: y > 0, right: y < 0; points behind the rear edge don't count)
    take the LiDAR points closer than `reach` to the chassis outline and keep the 3rd nearest, so
    one stray point decides nothing. Turn towards the side whose nearest obstacle is farther away.
    Nothing within reach on either side -> 0. Returns (direction, left_gap, right_gap) in metres.
    """
    gaps = {1: [], -1: []}
    for i, r in enumerate(ranges):
        if not (0.15 < r < 2.0):       # also drops inf / nan
            continue
        a = angle_min + i * angle_increment
        x, y = r * math.cos(a), r * math.sin(a)
        if x < -CHASSIS_HALF_LEN:
            continue
        gap = math.hypot(max(abs(x) - CHASSIS_HALF_LEN, 0.0), max(abs(y) - CHASSIS_HALF_WID, 0.0))
        if gap < reach:
            if y > 0.03:
                gaps[1].append(gap)
            elif y < -0.03:
                gaps[-1].append(gap)
            else:                      # dead ahead: counts for both sides
                gaps[1].append(gap)
                gaps[-1].append(gap)

    def third_nearest(v):
        return sorted(v)[2] if len(v) >= 3 else reach

    left, right = third_nearest(gaps[1]), third_nearest(gaps[-1])
    if left >= reach and right >= reach:
        return 0, left, right
    if abs(left - right) < 0.03:       # as tight on both sides: go where there are fewer points
        return (1 if len(gaps[1]) <= len(gaps[-1]) else -1), left, right
    return (1 if left > right else -1), left, right


class TurnAwayServer(Node):
    """The recovery tree's "TurnAway" step (config/navigate_backup_first.xml).

    Nav2's own Spin turns a fixed way whatever is around it; on 11/11 its "left first" turned the
    nose into obstacles on the left. This looks at one LiDAR scan and turns towards the side with
    more room, at most the angle the tree asks for. It publishes on /cmd_vel_nav like Nav2's
    recoveries, so the command still passes velocity_smoother, twist_mux (manual and stop locks)
    and collision_monitor. It lives in this process because nothing drives without this process
    anyway; it has its own executor thread so a turn never holds up the serial loop.
    """
    SPEED = 1.0   # rad/s; the same as pivot_min_speed's default

    def __init__(self, master):
        # use_global_arguments=False: ros2 launch renames every node in this process to
        # rover_master_node (__node:=...), and two nodes with one name confuse the ROS tools
        super().__init__('turn_away_server', use_global_arguments=False)
        self.master = master
        self.active = threading.Lock()
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel_nav', 10)
        self.server = ActionServer(
            self, Spin, 'turn_away', execute_callback=self.execute,
            goal_callback=lambda goal: GoalResponse.ACCEPT,
            cancel_callback=lambda handle: CancelResponse.ACCEPT,
            callback_group=ReentrantCallbackGroup())

    def execute(self, goal_handle):
        result = Spin.Result()
        if not self.active.acquire(blocking=False):
            goal_handle.abort()
            return result
        started = time.monotonic()
        try:
            most = min(abs(goal_handle.request.target_yaw) or 0.6, 1.6)
            ok, scan = wait_for_message(LaserScan, self, '/scan', qos_profile=qos_profile_sensor_data,
                                        time_to_wait=3.0)   # 1 s wasn't always enough on the loaded Pi
            if not ok:
                self.get_logger().warn('turn away: no LiDAR scan, not turning')
            else:
                way, left, right = pick_turn(scan.angle_min, scan.angle_increment, scan.ranges)
                if way == 0:
                    self.get_logger().info('turn away: nothing close on either side, not turning')
                else:
                    self.get_logger().info(
                        f"turn away: nearest obstacle {left:.2f} m on the left, {right:.2f} m on the "
                        f"right -> turning {'left' if way > 0 else 'right'} {math.degrees(most):.0f} deg")
                    self.turn(goal_handle, way, most)
        finally:
            self.cmd_pub.publish(Twist())
            self.active.release()
        took = time.monotonic() - started
        result.total_elapsed_time.sec = int(took)
        result.total_elapsed_time.nanosec = int((took % 1.0) * 1e9)
        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
        else:
            goal_handle.succeed()   # "did what could be done": the tree then tries to drive on
        return result

    def turn(self, goal_handle, way, most):
        start_theta = self.master.theta
        t0 = time.monotonic()
        cmd = Twist()
        cmd.angular.z = way * self.SPEED
        while rclpy.ok() and not goal_handle.is_cancel_requested:
            turned = abs(self.master.theta - start_theta)
            waited = time.monotonic() - t0
            if turned >= most:
                break
            if waited > 1.5 and turned < 0.1:
                self.get_logger().info('turn away: blocked (collision_monitor, manual or stop), giving up')
                break
            if waited > most / self.SPEED * 2.5 + 1.5:
                break
            self.cmd_pub.publish(cmd)
            time.sleep(0.05)


def main(args=None):
    rclpy.init(args=args)
    node = RoverMasterNode()
    # with the supervisor running, the tree uses its "escape" instead; one executor less to feed
    turn_away = turn_executor = None
    if not node.get_parameter('supervised').value:
        turn_away = TurnAwayServer(node)
        turn_executor = MultiThreadedExecutor(num_threads=2)   # 2: a cancel must get in while a turn runs
        turn_executor.add_node(turn_away)
        threading.Thread(target=turn_executor.spin, daemon=True).start()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        # Ctrl-C, or ros2 launch / systemd stopping us (rclpy turns SIGINT/SIGTERM into a shutdown)
        pass
    finally:
        # stop the motors before letting go of the port
        try:
            node.write("v 0.000 0.000\n")
        except Exception:
            pass
        # short enough to finish before ros2 launch escalates to SIGKILL; past that,
        # explore_preexec's death signal still takes explore down
        node.stop_explore(wait=True, grace=3.0)
        if turn_executor is not None:
            turn_executor.shutdown(timeout_sec=1.0)
            turn_away.destroy_node()
        if node.ser is not None and node.ser.is_open:
            node.ser.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
