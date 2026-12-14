#!/usr/bin/env python3
"""Direction-aware safety check for every drive command (manual sticks, web GUI, Nav2, recoveries).

    twist_mux -> /cmd_vel_mux -> THIS NODE -> /cmd_vel_guard -> collision_monitor -> /cmd_vel_safe
                                                                (footprint backstop)   -> rover_master_node

For each command it plays the motion forward against the newest LiDAR scan (rover_guard.py) and
passes it, slows it, turns it into the turn alone, or stops it. Moving away from something is
never refused. What stays as before: the stop latch and the manual lock (twist_mux, upstream),
collision_monitor's footprint check and its own stale-scan stop (downstream), and
rover_master_node's command watchdog.

No fresh scan = no motion: with the LiDAR silent for `scan_timeout` seconds every command becomes
zero (rule 'no_scan').

/rover/guard (String, JSON): {"rule": idle|clear|slow|ease|steer|stop|no_scan, "ask": [v, w],
"out": [v, w], "t": seconds to contact}. On every change and twice a second.
"""
import json
import os
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.abspath(sys.argv[0])))
import rover_guard as G  # noqa: E402


class SteerGuard(Node):
    def __init__(self):
        super().__init__('steer_guard')
        self.declare_parameter('lidar_x', 0.0)            # LiDAR ahead (+) of base_link, m
        self.declare_parameter('scan_timeout', 1.0)       # s without a scan before everything stops
        self.declare_parameter('slow_down', True)         # slow for things on the path (GUI switch)
        self.declare_parameter('check_turns', True)       # check turns on the spot (GUI switch)
        self.declare_parameter('margin_travel', G.DEFAULTS['margin_travel'])
        self.declare_parameter('margin_side', G.DEFAULTS['margin_side'])
        self.declare_parameter('horizon', G.DEFAULTS['horizon'])
        self.declare_parameter('min_points', G.DEFAULTS['min_points'])
        self.declare_parameter('hold', 0.4)               # s a refused move stays refused
        self.guard = G.Guard(self.cfg(), hold=float(self.get_parameter('hold').value))
        self.points = None
        self.scan_at = 0.0
        self.last = None
        self.last_pub = 0.0
        self.out = self.create_publisher(Twist, '/cmd_vel_guard', 10)
        self.state = self.create_publisher(String, '/rover/guard', 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Twist, '/cmd_vel_mux', self.on_cmd, 10)
        self.create_timer(0.5, self.heartbeat)
        self.get_logger().info('steer guard up: direction-aware safety check on /cmd_vel_mux')

    def cfg(self):
        return G.config(margin_travel=float(self.get_parameter('margin_travel').value),
                        margin_side=float(self.get_parameter('margin_side').value),
                        horizon=float(self.get_parameter('horizon').value),
                        min_points=int(self.get_parameter('min_points').value))

    def on_scan(self, msg):
        self.points = G.scan_points(msg.angle_min, msg.angle_increment, msg.ranges,
                                    lidar_x=float(self.get_parameter('lidar_x').value))
        self.scan_at = time.monotonic()

    def on_cmd(self, msg):
        now = time.monotonic()
        v, w = msg.linear.x, msg.angular.z
        self.guard.cfg = self.cfg()                        # parameters can be changed while running
        moving = abs(v) >= 0.01 or abs(w) >= 0.05
        if moving and (self.points is None or now - self.scan_at > float(self.get_parameter('scan_timeout').value)):
            vo, wo, rule, t = 0.0, 0.0, 'no_scan', 0.0
        else:
            vo, wo, rule, t = self.guard.filter(
                self.points if self.points is not None else [], v, w, now,
                slow_down=bool(self.get_parameter('slow_down').value),
                check_turns=bool(self.get_parameter('check_turns').value))
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = float(vo), float(wo)
        self.out.publish(cmd)
        self.report(rule, (v, w), (vo, wo), t, now)

    def report(self, rule, ask, out, t, now):
        if rule != self.last or now - self.last_pub > 0.5:
            if rule != self.last and rule in ('stop', 'steer', 'no_scan'):
                self.get_logger().info(f'{rule}: asked ({ask[0]:.2f} m/s, {ask[1]:.2f} rad/s), '
                                       f'sent ({out[0]:.2f}, {out[1]:.2f})', throttle_duration_sec=1.0)
            self.last, self.last_pub = rule, now
            self.state.publish(String(data=json.dumps({
                'rule': rule, 'ask': [round(ask[0], 2), round(ask[1], 2)],
                'out': [round(out[0], 2), round(out[1], 2)], 't': round(t, 2)})))

    def heartbeat(self):
        # nobody driving: say so, so a stale 'stop' doesn't stay on the GUI
        now = time.monotonic()
        if now - self.last_pub > 1.0:
            self.report('idle', (0.0, 0.0), (0.0, 0.0), 0.0, now)


def main():
    rclpy.init()
    node = SteerGuard()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
