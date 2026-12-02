#!/usr/bin/env python3
"""The rover's supervisor: gets it un-stuck, retries goals, runs auto-map to the end, and keeps
score. Optional (full_rover.launch.py autoheal:=true, the default in the trial); without it the
rover drives exactly as before, it just gives up sooner.

What it does, and why each part exists

  ESCAPE  (action "escape", called by the recovery tree config/navigate_autoheal.xml)
      When Nav2 can't carry on (stopped at an obstacle, wedged, can't turn), this looks at the
      LiDAR and drives the move that gets the rover clear: reverse, reverse while swinging the
      nose away from the obstacle, turn on the spot, or peel off a wall in a wide curve. It is
      re-decided 5 times a second and ends as soon as Nav2's next move is possible again. The
      choice of move is rover_escape.py. Commands go out on /cmd_vel_nav like Nav2's own, so they
      pass velocity_smoother, twist_mux (manual and stop win) and collision_monitor.

  GOAL KEEPER
      Nav2 gives up on a goal after a few failed recoveries ("aborted"). Before, that was the end:
      the rover sat there until someone helped. Now: get clear, wipe the costmaps' stale marks,
      ask the planner whether a route still exists on the map. Yes -> send the goal again. No
      (twice, 3 s apart) -> only then tell the user it can't be reached. It also watches for a
      rover that has a goal but hasn't moved for a while, and restarts that goal.

  AUTO-MAP KEEPER
      explore_lite crosses a target off for good after one failure and stops when its list is
      empty, even with half the room unmapped. When it stops, this node looks at the map itself:
      is there still an unexplored edge the rover can get to? If so it restarts explore_lite
      (fresh list) for another pass. When the map is closed (no reachable edge left), or two
      passes in a row added nothing, auto-map is done and the rover drives back to where it was
      when auto-map was pressed.

  MAP CHECK
      After a saved map is loaded: compare what the LiDAR sees with the map at the rover's
      supposed position. Fits -> fine. Doesn't -> the GUI asks where the rover really is. Once
      placed, it drives to the spot where the map was saved, as proof the map works.

  EXPERIENCE  (files in experience_dir, kept between runs)
      journal.jsonl     every stuck moment, what was tried, whether it worked, every time a
                        person had to take over
      escape_stats.json per situation ("forward and left blocked"), how often each move got the
                        rover going again. The escape prefers moves that worked before.
      totals.json       counts across runs, shown in the GUI (/rover/experience)
"""
import json
import math
import os
import sys
import threading
import time
from collections import deque

sys.path.insert(0, os.path.dirname(os.path.abspath(sys.argv[0])))
import rover_escape as E  # noqa: E402

import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse  # noqa: E402
from rclpy.callback_groups import ReentrantCallbackGroup  # noqa: E402
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor  # noqa: E402
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,  # noqa: E402
                       qos_profile_action_status_default, qos_profile_sensor_data)
from action_msgs.msg import GoalStatus, GoalStatusArray  # noqa: E402
from action_msgs.srv import CancelGoal  # noqa: E402
from geometry_msgs.msg import PoseStamped, Twist  # noqa: E402
from nav_msgs.msg import OccupancyGrid, Odometry, Path  # noqa: E402
from nav2_msgs.action import ComputePathToPose, NavigateToPose, Spin  # noqa: E402
from nav2_msgs.srv import ClearEntireCostmap  # noqa: E402
from lifecycle_msgs.msg import State as LifecycleState, Transition  # noqa: E402
from lifecycle_msgs.srv import ChangeState, GetState  # noqa: E402
from sensor_msgs.msg import LaserScan, PointCloud2  # noqa: E402
from sensor_msgs_py import point_cloud2  # noqa: E402
from std_msgs.msg import Header  # noqa: E402
from std_msgs.msg import Bool, String  # noqa: E402
try:
    from explore_lite_msgs.msg import ExploreStatus
except ImportError:  # explore_lite's workspace not sourced: auto-map keeper stays idle
    ExploreStatus = None

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
ACTIVE = (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING, GoalStatus.STATUS_CANCELING)


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def make_pose(x, y, yaw, stamp):
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.header.stamp = stamp
    p.pose.position.x, p.pose.position.y = float(x), float(y)
    p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2.0), math.cos(yaw / 2.0)
    return p


def near_obstacles(grid, width, height, cells):
    """bytearray: 1 for every cell within `cells` steps of an occupied cell."""
    near = bytearray(width * height)
    if cells <= 0:
        return near
    ring = [i for i, v in enumerate(grid) if v >= 50]
    for i in ring:
        near[i] = 1
    total = width * height
    for _ in range(cells):
        nxt = []
        for i in ring:
            x = i % width
            for j in (i - 1 if x > 0 else -1, i + 1 if x < width - 1 else -1, i - width, i + width):
                if 0 <= j < total and not near[j]:
                    near[j] = 1
                    nxt.append(j)
        ring = nxt
    return near


def find_frontiers(grid, width, height, resolution, origin, robot_xy, min_size_m, clear_m=0.0):
    """Unexplored edges the rover could still get to. Walk outwards from the rover through free
    cells only (value 0); an unknown cell touching a walked cell is an edge cell; edge cells that
    touch each other form one frontier; frontiers shorter than min_size_m don't count.
    clear_m > 0: the walk only uses free cells at least that far from anything occupied, i.e.
    floor the rover's body fits on. Without it the walk slipped through 5 cm gaps (between chair
    legs, under a table, a pinhole in a wall) and reported edges the rover could never reach:
    25-45 of them at once in the lab on 11/12.
    -> ([{'x', 'y': middle of the edge, 'gx', 'gy': the free cell next to its middle (where to
    drive), 'size': metres}], number of known cells in the map)."""
    known = sum(1 for v in grid if v >= 0)
    mx = int((robot_xy[0] - origin[0]) / resolution)
    my = int((robot_xy[1] - origin[1]) / resolution)
    if not (0 <= mx < width and 0 <= my < height):
        return [], known
    start = my * width + mx
    near = near_obstacles(grid, width, height, int(round(clear_m / resolution)))
    if grid[start] != 0 or near[start]:           # not on open floor (next to a wall): nearest open cell
        best = None
        for dy in range(-16, 17):
            for dx in range(-16, 17):
                x, y = mx + dx, my + dy
                if 0 <= x < width and 0 <= y < height and grid[y * width + x] == 0 and not near[y * width + x]:
                    d = dx * dx + dy * dy
                    if best is None or d < best[0]:
                        best = (d, y * width + x)
        if best is None:
            return [], known
        start = best[1]
    seen = bytearray(width * height)
    seen[start] = 1
    queue = deque([start])
    edge = {}                                     # unknown cell -> the free cell it was reached from
    total = width * height
    while queue:
        i = queue.popleft()
        x = i % width
        for j in (i - 1 if x > 0 else -1, i + 1 if x < width - 1 else -1, i - width, i + width):
            if j < 0 or j >= total or seen[j]:
                continue
            v = grid[j]
            if v == 0:
                seen[j] = 1
                if not near[j]:
                    queue.append(j)
            elif v < 0:
                seen[j] = 2
                edge[j] = i
    out = []
    need = max(1, int(min_size_m / resolution))
    while edge:
        first, parent = edge.popitem()
        stack = [first]
        cells = [(first, parent)]
        while stack:
            i = stack.pop()
            x = i % width
            for dy in (-width, 0, width):
                for dx in (-1, 0, 1):
                    j = i + dy + dx
                    if j in edge and abs((j % width) - x) <= 1:
                        cells.append((j, edge.pop(j)))
                        stack.append(j)
        if len(cells) < need:
            continue
        cx = sum(c % width for c, _ in cells) / len(cells)
        cy = sum(c // width for c, _ in cells) / len(cells)
        _, free = min(cells, key=lambda c: (c[0] % width - cx) ** 2 + (c[0] // width - cy) ** 2)
        out.append({'x': origin[0] + (cx + 0.5) * resolution, 'y': origin[1] + (cy + 0.5) * resolution,
                    'gx': origin[0] + (free % width + 0.5) * resolution,
                    'gy': origin[1] + (free // width + 0.5) * resolution,
                    'size': len(cells) * resolution})
    return out, known


def reachable_frontiers(grid, width, height, resolution, origin, robot_xy, min_size_m):
    found, known = find_frontiers(grid, width, height, resolution, origin, robot_xy, min_size_m)
    return len(found), known


class Experience:
    """The files that survive between runs."""

    def __init__(self, folder, logger):
        self.folder = folder
        self.log = logger
        self.lock = threading.Lock()
        self.run_id = time.strftime('%Y%m%d-%H%M%S')
        self.run = {'escapes': 0, 'escapes_worked': 0, 'goals_reached': 0, 'goals_failed': 0,
                    'auto_retries': 0, 'interventions': 0, 'boxed_in': 0, 'stalls': 0}
        self.stats = {}     # context -> move -> [worked, failed]
        self.totals = {'runs': 0}
        try:
            os.makedirs(folder, exist_ok=True)
            self.stats = self._load('escape_stats.json', {})
            self.totals = self._load('totals.json', {'runs': 0})
            self.totals['runs'] = int(self.totals.get('runs', 0)) + 1
            self._save('totals.json', self.totals)
        except OSError as e:
            self.log.warn(f'experience folder {folder}: {e}; nothing will be remembered')

    def _load(self, name, default):
        try:
            with open(os.path.join(self.folder, name)) as f:
                return json.load(f)
        except (OSError, ValueError):
            return default

    def _save(self, name, data):
        tmp = os.path.join(self.folder, name + '.tmp')
        with open(tmp, 'w') as f:
            json.dump(data, f, indent=1)
        os.replace(tmp, os.path.join(self.folder, name))   # whole file or nothing (power cuts)

    def note(self, entry, **fields):
        """One line in the journal."""
        try:
            with self.lock, open(os.path.join(self.folder, 'journal.jsonl'), 'a') as f:
                f.write(json.dumps(dict(t=round(time.time(), 1), run=self.run_id, type=entry, **fields)) + '\n')
        except OSError:
            pass

    def count(self, key, n=1):
        with self.lock:
            self.run[key] = self.run.get(key, 0) + n
            self.totals[key] = int(self.totals.get(key, 0)) + n
            try:
                self._save('totals.json', self.totals)
            except OSError:
                pass

    def rates(self, context):
        """{move: share of times it got the rover going} for moves tried at least twice here."""
        with self.lock:
            # a move that fails everywhere (this chassis won't turn on the spot on this floor) should
            # not be re-learned from scratch in every new situation: fall back on its overall record
            total = {}
            for moves in self.stats.values():
                for m, (w, f) in moves.items():
                    t = total.setdefault(m, [0, 0])
                    t[0] += w
                    t[1] += f
            out = {m: (w + 1.0) / (w + f + 2.0) for m, (w, f) in total.items() if w + f >= 3}
            out.update({m: (w + 1.0) / (w + f + 2.0) for m, (w, f) in self.stats.get(context, {}).items()
                        if w + f >= 2})
            return out

    def learn(self, context, move, worked):
        with self.lock:
            cell = self.stats.setdefault(context, {}).setdefault(move, [0, 0])
            cell[0 if worked else 1] += 1
            try:
                self._save('escape_stats.json', self.stats)
            except OSError:
                pass

    def summary(self):
        with self.lock:
            return {'run': dict(self.run), 'all': dict(self.totals)}


class Autonomy(Node):
    def __init__(self):
        super().__init__('rover_autonomy_node')
        self.declare_parameter('experience_dir', os.path.expanduser('~/.rover/experience'))
        self.declare_parameter('lidar_x', 0.0)             # LiDAR ahead (+) of base_link, m
        self.declare_parameter('guard', 'zones')           # steer = judge moves the way steer_guard_node does
        self.declare_parameter('bump_memory', False)       # remember stalled pushes as unseen obstacles
        E.use_guard(str(self.get_parameter('guard').value) == 'steer')
        self.declare_parameter('escape_budget_sec', 10.0)  # longest one escape may take
        self.declare_parameter('goal_retries', 4)          # re-sends without getting closer before giving up
        self.declare_parameter('arrive_radius', 0.35)   # m: this close and Nav2 asks for help = arrived
        self.declare_parameter('stall_sec', 15.0)          # goal active, rover not moving: restart the goal
        # who picks auto-map's targets: 'builtin' (this node) or 'explore_lite' (the separate program)
        self.declare_parameter('explorer', 'builtin')
        self.declare_parameter('explore_max_passes', 6)
        self.declare_parameter('explore_max_minutes', 15.0)  # auto-map longer than this: stop and drive back (0 = no limit)
        self.declare_parameter('explore_radius', 0.0)        # m from the start auto-map may go (0 = anywhere); for areas with no walls round them
        self.declare_parameter('home_retries', 2)            # extra attempts to get back to the start
        self.declare_parameter('explore_min_frontier', 0.5)  # m, the same as explore_params.yaml
        self.declare_parameter('explore_clearance', 0.25)    # m: an edge only counts if floor this far from anything leads to it
        self.declare_parameter('explore_patience_sec', 20.0)  # s next to an edge before deciding it won't fill in (was 45)
        self.declare_parameter('retreat', True)              # no room to turn: back out the way it came
        self.declare_parameter('return_home', True)        # drive back to the start after auto-map
        self.declare_parameter('map_check_min', 0.55)      # scan/map agreement that counts as "fits"

        self.exp = Experience(os.path.expanduser(str(self.get_parameter('experience_dir').value)),
                              self.get_logger())
        group = ReentrantCallbackGroup()
        self.lock = threading.RLock()

        # ---- what the rover knows right now
        self.scan = None
        self.scan_at = 0.0
        self.odom = (0.0, 0.0, 0.0)
        self.odom_at = 0.0
        self.map_pose = None            # (x, y, yaw) on the SLAM map
        self.trail = deque(maxlen=80)   # where it has been: (x, y) on the map
        self.retreating = False
        self.retreated_at = 0.0
        self.boxed_run = 0              # escapes in a row that found no move at all
        self.escape_spots = []          # (time, odom) of recent escapes
        self.map_pose_at = 0.0
        self.mode = 'manual'
        self.safety = {}
        self.plan = None                # [(x, y)] in the map frame
        self.plan_at = 0.0
        self.map_msg = None
        self.map_at = 0.0
        self.statuses = {}              # goal id -> status
        self.statuses_seen = False
        self.exploring = False
        self.explore_state = ''

        # ---- what it is trying to do
        self.task = None                # {'kind': user|home|mapcheck, 'pose': PoseStamped, ...}
        self.healing = False
        self.expect_cancel_until = 0.0  # our own cancels aren't "the user cancelled"
        self.escaping = False
        self.escape_lock = threading.Lock()
        self.last_escape = None         # {'context', 'move', 'at', 'pose', 'judged'}
        self.bumps = []                 # [{'pts': [(x, y) in map], 'at'}]: things it drove into that the LiDAR can't see
        self.stalls_seen = None
        self.idle_escapes = None        # {'n', 'at', 'pose'}: escapes in a row that found nothing to do
        self.progress_anchor = None     # (x, y, yaw, t) odom pose at the last sign of movement
        self.session = None             # auto-map: {'start': (x,y,yaw), 'pass': n, 'known': cells, ...}
        self.idle_since = None
        self.pending_map_test = None
        self.maps_last_at = 0.0
        self.state = 'idle'
        self.detail = ''

        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data, callback_group=group)
        self.create_subscription(Odometry, '/odom', self.on_odom, 5, callback_group=group)
        self.create_subscription(PoseStamped, '/rover/pose', self.on_map_pose, 5, callback_group=group)
        self.create_subscription(String, '/rover/mode', self.on_mode, 10, callback_group=group)
        self.create_subscription(String, '/rover/safety', self.on_safety, 5, callback_group=group)
        self.create_subscription(Path, '/plan', self.on_plan, 5, callback_group=group)
        self.create_subscription(PoseStamped, '/goal_pose', self.on_user_goal, 10, callback_group=group)
        self.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status', self.on_status,
                                 qos_profile_action_status_default, callback_group=group)
        self.create_subscription(Bool, '/rover/explore_status', self.on_explore_running, 10, callback_group=group)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, LATCHED, callback_group=group)
        self.create_subscription(String, '/rover/maps/state', self.on_maps_state, 10, callback_group=group)
        self.create_subscription(String, '/rover/autonomy/cmd', self.on_cmd, 10, callback_group=group)
        if ExploreStatus is not None:
            self.create_subscription(ExploreStatus, '/explore/status', self.on_explore_status,
                                     QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL),
                                     callback_group=group)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel_nav', 10)
        self.bump_pub = self.create_publisher(PointCloud2, '/rover/bumps', 5)
        self.planner_now = 'GridBased'
        self.planner_pub = self.create_publisher(String, '/planner_selector', QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.event_pub = self.create_publisher(String, '/rover/nav_event', 10)
        self.status_pub = self.create_publisher(String, '/rover/autonomy', 10)
        self.exp_pub = self.create_publisher(String, '/rover/experience', LATCHED)
        self.explore_toggle_pub = self.create_publisher(Bool, '/rover/toggle_explore', 10)
        self.explore_ctl_pub = self.create_publisher(String, '/rover/explore_ctl', 10)
        self.explore_resume_pub = self.create_publisher(Bool, '/explore/resume', 10)
        self.explore_anchor = None      # (x, y, yaw, t): where the rover last was seen to move while mapping
        self.nudging = False

        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose', callback_group=group)
        self.plan_client = ActionClient(self, ComputePathToPose, 'compute_path_to_pose', callback_group=group)
        self.nav_cancel = self.create_client(CancelGoal, '/navigate_to_pose/_action/cancel_goal', callback_group=group)
        self.clear_global = self.create_client(ClearEntireCostmap, '/global_costmap/clear_entirely_global_costmap',
                                               callback_group=group)
        self.clear_local = self.create_client(ClearEntireCostmap, '/local_costmap/clear_entirely_local_costmap',
                                              callback_group=group)
        # slam_toolbox sometimes stays stuck half-started (seen twice in ten simulator starts: it
        # logs "Configuring" and never "Activating"): no map, nothing can navigate
        self.slam_state = self.create_client(GetState, '/slam_toolbox/get_state', callback_group=group)
        self.slam_change = self.create_client(ChangeState, '/slam_toolbox/change_state', callback_group=group)
        self.started = time.monotonic()
        self.slam_checked = 0.0
        self.slam_busy = False
        self.escape_server = ActionServer(
            self, Spin, 'escape', execute_callback=self.escape_action,
            goal_callback=lambda goal: GoalResponse.ACCEPT,
            cancel_callback=lambda handle: CancelResponse.ACCEPT, callback_group=group)

        self.create_timer(0.5, self.tick, callback_group=group)
        self.create_timer(5.0, self.publish_experience, callback_group=group)
        self.create_timer(1.0, self.publish_bumps, callback_group=group)
        self.publish_experience()
        self.get_logger().info(f'Supervisor up. Experience in {self.exp.folder} (run {self.exp.totals.get("runs")})')

    # ------------------------------------------------------------------ inputs

    def on_scan(self, msg):
        self.scan, self.scan_at = msg, time.monotonic()

    def on_odom(self, msg):
        p = msg.pose.pose
        self.odom = (p.position.x, p.position.y, yaw_of(p.orientation))
        self.odom_at = time.monotonic()

    def on_map_pose(self, msg):
        p = msg.pose
        self.map_pose = (p.position.x, p.position.y, yaw_of(p.orientation))
        self.map_pose_at = time.monotonic()
        # the way it came, a point every 25 cm (about 20 m): followed backwards to get out of a
        # spot with no room to turn
        if not self.retreating and (not self.trail or math.hypot(
                self.trail[-1][0] - p.position.x, self.trail[-1][1] - p.position.y) >= 0.25):
            self.trail.append((p.position.x, p.position.y))

    def on_safety(self, msg):
        try:
            self.safety = json.loads(msg.data)
        except ValueError:
            return
        n = self.safety.get('stalls')
        if n is None:
            return
        if self.stalls_seen is not None and n > self.stalls_seen and self.safety.get('mode') == 'auto':
            self.on_bump(self.safety.get('stall_cmd') or [0.0, 0.0], float(self.safety.get('stall_run') or 0.0))
        self.stalls_seen = n

    # ------------------------------------------------------------------ bumps (what the LiDAR can't see)

    def on_bump(self, cmd, run=1.0):
        """The motors pushed and the wheels stood still: the rover is against something. If the
        LiDAR saw it, collision_monitor would have stopped short, so it is below or above the
        beam (a chair's feet, a table's foot rail). Remember that edge of the chassis as an
        obstacle: the escape backs off it, and both costmaps get it so the next route goes round."""
        vx = float(cmd[0])
        pose = self.map_pose
        if abs(vx) < 0.2 or pose is None or time.monotonic() - self.map_pose_at > 2.0:
            return                      # a turn on the spot that didn't start is tyre scrub, not a bump
        if not self.get_parameter('bump_memory').value:
            # Off by default since 11/12 17:00: a push that was only slow to start left a phantom
            # obstacle in both route maps for 10 minutes, and routes bent round nothing.
            self.get_logger().info(f'wheels stood still (asked {vx:.2f} m/s, rolled {run:.2f} m): noted, not mapped',
                                   throttle_duration_sec=5.0)
            return
        if run < 0.15:
            # The wheels never got going: that is the motors not answering (seen 11/12 16:10:
            # forward dead for seconds in open floor, reverse fine), not something in the way.
            # A bump marked moments ago was most likely the start of the same drop-out: forget it.
            now = time.monotonic()
            recent = [b for b in self.bumps if 3.0 < now - b['at'] < 30.0]   # not the one just made
            dropped = len(recent)
            self.bumps = [b for b in self.bumps if b not in recent]
            self.exp.count('motor_no_start')
            self.get_logger().warn(f'motors did not start (asked {vx:.2f} m/s, rolled {run:.2f} m): not counted as a bump'
                                   + (f'; {dropped} recent bump mark(s) removed' if dropped else ''))
            self.set_state(self.state, 'motors not responding')
            self.publish_bumps()
            return
        edge = math.copysign(E.HALF_LEN + 0.07, vx)
        c, s = math.cos(pose[2]), math.sin(pose[2])
        pts = [(pose[0] + c * edge - s * y, pose[1] + s * edge + c * y) for y in (-0.26, -0.13, 0.0, 0.13, 0.26)]
        self.bumps.append({'pts': pts, 'at': time.monotonic()})
        del self.bumps[:-30]
        self.exp.count('bumps')
        self.exp.note('bump', pose=pose, cmd=list(cmd))
        self.get_logger().info(f'bump: drove into something the LiDAR does not see at ({pose[0]:.1f}, {pose[1]:.1f}); '
                               f'marked, {len(self.bumps)} remembered')
        self.publish_bumps()
        with self.lock:
            task = self.task
            if task is None or self.healing or self.escaping:
                return
            self.healing = True
        self.cancel_nav()
        threading.Thread(target=self.heal, args=(task, 'bumped into something the LiDAR cannot see'),
                         daemon=True).start()

    def bump_points(self):
        now = time.monotonic()
        self.bumps = [b for b in self.bumps if now - b['at'] < 600.0]
        return [p for b in self.bumps for p in b['pts']]

    def publish_bumps(self):
        pts = self.bump_points()
        header = Header(frame_id='map', stamp=self.get_clock().now().to_msg())
        self.bump_pub.publish(point_cloud2.create_cloud_xyz32(header, [(x, y, 0.3) for x, y in pts]))

    def on_plan(self, msg):
        self.plan = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        self.plan_at = time.monotonic()

    def on_map(self, msg):
        self.map_msg, self.map_at = msg, time.monotonic()

    def on_mode(self, msg):
        mode = msg.data.strip().lower()
        if mode == self.mode:
            return
        was, self.mode = self.mode, mode
        if mode == 'manual' and was == 'auto':
            busy = self.task is not None or self.session is not None
            if busy:
                # a person took over while the rover was on a job: that is the number to drive down
                what = 'escaping' if self.escaping else self.state
                self.exp.count('interventions')
                self.exp.note('intervention', during=what, detail=self.detail,
                              blocked=self.blocked_now(), pose=self.map_pose)
                self.get_logger().info(f'Taken over by a person while {what}')
            with self.lock:
                self.task = None
                self.session = None
                self.healing = False
        elif mode == 'auto' and self.pending_map_test and time.monotonic() < self.pending_map_test['until']:
            test, self.pending_map_test = self.pending_map_test, None
            self.start_map_test(test)

    def on_user_goal(self, msg):
        """A goal clicked in the GUI (or sent from RViz/Foxglove)."""
        with self.lock:
            self.task = {'kind': 'user', 'pose': msg, 'tries': 0, 'heals': 0, 'best': None,
                         'at': time.monotonic(), 'no_route': 0}
            self.healing = False
            task = self.task
        self.set_planner('GridBased')      # a person's goal may cross floor not mapped yet
        self.progress_anchor = None
        threading.Thread(target=self.precheck, args=(task,), daemon=True).start()

    def precheck(self, task):
        """A goal nothing can reach (outside the walls, inside furniture) should be refused in a few
        seconds, not after Nav2 has run through all its recoveries. Ask the planner straight away;
        two "no route" answers 3 s apart, with the costmap wiped in between, and it is called off."""
        time.sleep(0.7)
        if self.task is not task or self.route_exists(task['pose']) is not False:
            return
        # Hemmed in where it stands (things within 0.9 m): the planner says "no route" because of
        # the START, not the goal. That is for the escape and the retry to sort out, not for here.
        pts = self.points(max_age=1.0)
        if pts is None or E.centre_clear(pts, cap=0.9) < 0.9:
            return
        self.clear_costmaps()
        time.sleep(3.0)
        if self.task is not task or self.healing or self.route_exists(task['pose']) is not False:
            return
        if self.look_then_route(task) is not False or self.task is not task or self.healing:
            return
        self.cancel_nav()
        self.give_up(task, 'no route on the map')

    def look_then_route(self, task):
        """The last check before "no route". SLAM only re-reads the room when the rover has moved
        0.5 m or turned ~30 deg; standing still, something that was in the way a minute ago (a
        person, a box since taken away) stays on the map for ever, and a rover that won't move
        because "there's no route" never finds out. So: move a little, let the map refresh, ask again."""
        if not self.may_drive() or self.escaping:
            return False
        self.set_state('retrying', 'no route: moving a little to refresh the map')
        self.look(lambda: self.task is task, None)
        if self.task is not task:
            return None
        self.clear_costmaps()
        time.sleep(1.5)
        return self.route_exists(task['pose'])

    def on_cmd(self, msg):
        try:
            cmd = json.loads(msg.data)
        except ValueError:
            return
        if cmd.get('op') == 'home' and self.session_start_pose is not None:
            self.send_task('home', self.session_start_pose)

    session_start_pose = None

    # ------------------------------------------------------------------ small helpers

    def event(self, name, **fields):
        self.event_pub.publish(String(data=json.dumps(dict(event=name, at=time.time(), **fields))))

    @staticmethod
    def can_turn(pts):
        """Room to turn the rover round here: one way or the other it can swing about 60 degrees
        on the spot before a corner meets something. (A few degrees each way is not turning: in
        a 0.95 m lane that was 34 escapes of wiggling, simulator 11/12.)"""
        return max(E.rollout(pts, 0.0, 1.3, horizon=1.2)[0], E.rollout(pts, 0.0, -1.3, horizon=1.2)[0]) >= 0.8

    def retreat(self, should_stop, budget=8.0, max_dist=3.0):
        """Follow the trail backwards until the rover can turn again. -> 'free' | 'held' | 'end'.
        Every command still goes through the safety check; someone standing behind = it waits."""
        self.retreating = True
        self.retreated_at = time.monotonic()
        self.set_state('escaping', 'no room to turn: backing out the way it came')
        t0 = time.monotonic()
        start = self.odom
        held_since = None
        moved_ref = (self.odom, t0)
        outcome = 'end'
        try:
            while rclpy.ok() and not should_stop() and self.may_drive() and time.monotonic() - t0 < budget:
                pts, pose = self.points(max_age=0.6), self.map_pose
                if pts is None or pose is None:
                    self.cmd_pub.publish(Twist())
                    time.sleep(0.1)
                    continue
                z = E.zones(pts)
                gone = math.hypot(self.odom[0] - start[0], self.odom[1] - start[1])
                if gone > 0.3 and self.can_turn(pts) and E.centre_clear(pts) >= E.PLANNER_CLEAR:
                    outcome = 'free'
                    break
                if gone > max_dist:
                    break
                while self.trail and math.hypot(self.trail[-1][0] - pose[0], self.trail[-1][1] - pose[1]) < 0.35:
                    self.trail.pop()
                if not self.trail:
                    break
                tx, ty = E.to_frame(self.trail[-1][0], self.trail[-1][1], pose)
                if tx > 0.1:      # it came in backwards: the way out is ahead
                    v, w = 0.25, max(-0.6, min(0.6, 1.2 * math.atan2(ty, tx)))
                else:
                    v, w = -0.25, max(-0.6, min(0.6, 1.2 * math.atan2(-ty, -tx)))
                if E.move_refused(pts, z, v, w):
                    turn = w
                    w = 0.0       # the curve is refused: straight along the lane
                    if E.move_refused(pts, z, v, w) and abs(turn) > 0.06:
                        # skewed in the lane (a corner is nearly on a wall, so neither way along it
                        # is allowed): square up to the way out first, on the spot, then roll
                        spin = math.copysign(1.3, turn)
                        if not E.move_refused(pts, z, 0.0, spin):
                            v, w = 0.0, spin
                now = time.monotonic()
                o, t_ref = moved_ref
                if math.hypot(self.odom[0] - o[0], self.odom[1] - o[1]) > 0.03 or abs(E.wrap(self.odom[2] - o[2])) > 0.05:
                    moved_ref = (self.odom, now)
                if E.move_refused(pts, z, v, w) or now - moved_ref[1] > 1.5:
                    self.cmd_pub.publish(Twist())
                    held_since = held_since or now
                    if now - held_since > 2.5:
                        outcome = 'held'      # something behind it: nothing more to do here
                        break
                    time.sleep(0.1)
                    continue
                held_since = None
                cmd = Twist()
                cmd.linear.x, cmd.angular.z = v, w
                self.cmd_pub.publish(cmd)
                time.sleep(0.1)
        finally:
            for _ in range(3):
                self.cmd_pub.publish(Twist())
                time.sleep(0.02)
            self.retreating = False
        gone = math.hypot(self.odom[0] - start[0], self.odom[1] - start[1])
        self.get_logger().info(f'backed out {gone:.1f} m the way it came: {outcome}')
        self.exp.note('retreat', outcome=outcome, dist=round(gone, 2), pose=self.map_pose)
        return outcome

    def set_state(self, state, detail=''):
        if (state, detail) != (self.state, self.detail):
            self.state, self.detail = state, detail
            if detail:
                self.get_logger().info(f'[{state}] {detail}')

    def points(self, max_age=1.0):
        scan = self.scan
        if scan is None or time.monotonic() - self.scan_at > max_age:
            return None
        pts = E.scan_points(scan.angle_min, scan.angle_increment, scan.ranges,
                            lidar_x=float(self.get_parameter('lidar_x').value))
        pose = self.map_pose
        if self.bumps and pose is not None:      # remembered bumps count like LiDAR points
            c, s = math.cos(pose[2]), math.sin(pose[2])
            for mx, my in self.bump_points():
                dx, dy = mx - pose[0], my - pose[1]
                if dx * dx + dy * dy < 6.25:
                    pts.append((c * dx + s * dy, -s * dx + c * dy))
        return pts

    def blocked_now(self):
        pts = self.points()
        return E.context_key(E.zones(pts)) if pts is not None else '?'

    def route_target(self, ahead=0.8):
        """A point on the current route about `ahead` metres along it from the rover, in base_link.
        None when there is no fresh route (then the escape heads for the widest opening)."""
        plan, pose = self.plan, self.map_pose
        if not plan or pose is None or time.monotonic() - self.plan_at > 120.0 \
                or time.monotonic() - self.map_pose_at > 1.0:
            return None
        near = min(range(len(plan)), key=lambda i: (plan[i][0] - pose[0]) ** 2 + (plan[i][1] - pose[1]) ** 2)
        if math.hypot(plan[near][0] - pose[0], plan[near][1] - pose[1]) > 1.5:
            return None                     # that route isn't about here any more
        i = near
        while i < len(plan) - 1 and math.hypot(plan[i][0] - pose[0], plan[i][1] - pose[1]) < ahead:
            i += 1
        return E.to_frame(plan[i][0], plan[i][1], pose)

    def nav_active(self):
        return any(s in ACTIVE for s in self.statuses.values())

    def may_drive(self):
        return self.mode == 'auto' and not self.safety.get('estop', False)

    def call(self, client, request, wait=2.0):
        """A service call from a worker thread (never from a callback)."""
        if not client.wait_for_service(timeout_sec=wait):
            return None
        done = threading.Event()
        future = client.call_async(request)
        future.add_done_callback(lambda f: done.set())
        done.wait(wait + 1.0)
        return future.result() if future.done() else None

    def clear_costmaps(self):
        self.call(self.clear_local, ClearEntireCostmap.Request())
        self.call(self.clear_global, ClearEntireCostmap.Request())

    def cancel_nav(self):
        self.expect_cancel_until = time.monotonic() + 3.0
        if self.nav_cancel.service_is_ready():
            self.nav_cancel.call_async(CancelGoal.Request())

    def route_exists(self, pose, wait=6.0, planner='GridBased'):
        """Ask Nav2's planner for a route from here. True / False / None (planner didn't answer)."""
        if not self.plan_client.wait_for_server(timeout_sec=2.0):
            return None
        goal = ComputePathToPose.Goal()
        goal.goal = pose
        goal.goal.header.stamp = self.get_clock().now().to_msg()
        goal.planner_id = planner
        goal.use_start = False
        done = threading.Event()
        out = {}

        def got_result(f):
            try:
                out['path'] = f.result().result.path
            except Exception:
                pass
            done.set()

        def accepted(f):
            handle = f.result()
            if handle is None or not handle.accepted:
                done.set()
                return
            handle.get_result_async().add_done_callback(got_result)

        self.plan_client.send_goal_async(goal).add_done_callback(accepted)
        if not done.wait(wait) or 'path' not in out:
            return None
        return len(out['path'].poses) > 1

    # ------------------------------------------------------------------ escape

    def escape_action(self, goal_handle):
        """The recovery tree's Escape step. Always "succeeds" (it did what could be done); the
        tree then tries to drive on, and counts its own retries."""
        t0 = time.monotonic()
        budget = float(goal_handle.request.time_allowance.sec) or float(self.get_parameter('escape_budget_sec').value)
        if self.at_goal():
            # Nav2 is asking for help a step away from the goal (it can't finish its last little
            # turn or creep on this chassis). That is "arrived", not "stuck": stop here and say so,
            # instead of shuffling about to line up.
            self.get_logger().info('close enough to the goal: calling it reached')
            self.exp.count('arrived_close')
            self.cancel_nav()
            self.goal_done()
        else:
            self.run_escape(lambda: goal_handle.is_cancel_requested, budget, source='nav2')
        result = Spin.Result()
        took = time.monotonic() - t0
        result.total_elapsed_time.sec = int(took)
        result.total_elapsed_time.nanosec = int((took % 1.0) * 1e9)
        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
        else:
            goal_handle.succeed()
        return result

    def at_goal(self):
        task, pose = self.task, self.map_pose
        if task is None or pose is None or self.healing:
            return False
        g = task['pose'].pose.position
        return math.hypot(g.x - pose[0], g.y - pose[1]) < float(self.get_parameter('arrive_radius').value)

    def run_escape(self, should_stop, budget, source):
        """Drive clear. -> 'free' | 'already_free' | 'boxed' | 'timeout' | 'stopped' | 'no_scan' | 'busy'."""
        if not self.escape_lock.acquire(blocking=False):
            return 'busy'
        self.escaping = True
        t0 = time.monotonic()
        outcome = 'timeout'
        first = None
        used = []
        chosen = previous = None
        chosen_at = 0.0
        move_since = 0.0
        refused = {}                 # move -> time until which it is left out (it didn't move the rover)
        boxed_since = None
        # Nav2 asked for help, but nothing is in the way by our reckoning, twice running at the
        # same spot: we are wrong about something (a rover part in the LiDAR's view just ahead of
        # the bumper does this). Move ~0.5 m anyway, whichever allowed move scores best: it changes
        # the picture, and it is the movement the LiDAR self-filter needs to learn that part.
        idle = self.idle_escapes
        force = (idle is not None and idle['n'] >= 1 and t0 - idle['at'] < 30.0
                 and math.hypot(self.odom[0] - idle['pose'][0], self.odom[1] - idle['pose'][1]) < 0.3)
        best_room, best_room_at = 0.0, t0
        moved_ref = (self.odom, t0)  # for "commanded but not moving"
        start = self.odom
        info = {}
        try:
            # No room to turn either way (a lane between a wall and furniture, a dead end): don't
            # shuffle on the spot, back out the way it came until there is room to turn.
            pts = self.points(max_age=0.6)
            # the same spot again and again (3 escapes within 25 s and 0.6 m): whatever the menu
            # of moves is doing here, it isn't getting the rover out
            self.escape_spots = [(t, o) for t, o in self.escape_spots if t0 - t < 25.0]
            churn = sum(1 for t, o in self.escape_spots
                        if math.hypot(o[0] - self.odom[0], o[1] - self.odom[1]) < 0.6) >= 2
            if pts is not None and self.get_parameter('retreat').value:
                z = E.zones(pts)
                if (churn or not self.can_turn(pts)) and len(self.trail) >= 3:
                    first = (E.context_key(z), 'retreat')
                    used.append('retreat')
                    self.retreat(should_stop, budget=budget)
                    moved_ref = (self.odom, time.monotonic())
            while rclpy.ok():
                now = time.monotonic()
                if should_stop() or not self.may_drive():
                    outcome = 'stopped'
                    break
                if now - t0 > budget:
                    outcome = 'timeout'
                    break
                pts = self.points(max_age=0.6)
                if pts is None:
                    self.cmd_pub.publish(Twist())
                    if now - t0 > 2.5:
                        outcome = 'no_scan'
                        break
                    time.sleep(0.1)
                    continue
                target = self.route_target()
                if now - chosen_at >= 0.2:
                    if force:
                        if math.hypot(self.odom[0] - start[0], self.odom[1] - start[1]) > 0.5 \
                                or abs(E.wrap(self.odom[2] - start[2])) > 0.9 or now - t0 > 4.0:
                            outcome = 'free'
                            break
                    elif E.is_free(pts, target):
                        outcome = 'free' if first else 'already_free'
                        break
                    elif E.zones_free(pts, target):
                        # allowed to move, but too close to something for the planner. Keep making
                        # room; if 2 s bring no more of it (a narrow gap), this is as good as it gets.
                        room = E.centre_clear(pts)
                        if room > best_room + 0.02:
                            best_room, best_room_at = room, now
                        elif now - best_room_at > 2.0:
                            outcome = 'free' if first else 'already_free'
                            break
                    else:
                        best_room_at = now
                    live_refused = {m for m, until in refused.items() if until > now}
                    context = E.context_key(E.zones(pts))
                    learned = dict(self.exp.rates(context))
                    learned.update({m: 0.0 for m in live_refused})
                    name, info = E.choose(pts, target, learned=learned, previous=previous)
                    if name in live_refused and len(info['options']) > 1:
                        name = next((o[0] for o in info['options'] if o[0] not in live_refused), name)
                    # Stay with a move for at least a second while it is still allowed. Re-picking
                    # every 0.2 s made it swap forward / back / turn ten times in ten seconds when
                    # the options scored alike (11/12 16:00): the motors never got going either way.
                    if chosen and name != chosen and now - move_since < 1.0 and chosen not in live_refused \
                            and any(o[0] == chosen for o in info['options']):
                        name = chosen
                    if name is None:
                        self.cmd_pub.publish(Twist())
                        boxed_since = boxed_since or now
                        self.set_state('boxed', 'no way out on any side: waiting for room')
                        if now - boxed_since > 3.0:
                            outcome = 'boxed'
                            break
                        time.sleep(0.1)
                        continue
                    boxed_since = None
                    if name != chosen:
                        if first is None:
                            first = (context, name)
                        if not used or used[-1] != name:
                            used.append(name)
                        self.set_state('escaping', f'{name.replace("_", " ")} ({info["context"]}, '
                                                   f'{info["clearance"]:.2f} m clear)')
                        moved_ref = (self.odom, now)
                        move_since = now
                    chosen = previous = name
                    chosen_at = now
                # is the rover actually doing it? (collision_monitor may see it differently)
                o, t_ref = moved_ref
                if math.hypot(self.odom[0] - o[0], self.odom[1] - o[1]) > 0.03 \
                        or abs(E.wrap(self.odom[2] - o[2])) > 0.08:
                    moved_ref = (self.odom, now)
                elif now - t_ref > 1.0 and chosen:     # the master node cuts a stalled push at 0.8 s
                    refused[chosen] = now + 4.0
                    chosen_at = 0.0
                    moved_ref = (self.odom, now)
                    continue
                cmd = Twist()
                cmd.linear.x, cmd.angular.z = E.MOVES[chosen]
                self.cmd_pub.publish(cmd)
                if math.hypot(self.odom[0] - start[0], self.odom[1] - start[1]) > 1.5:
                    outcome = 'free'
                    break
                time.sleep(0.05)
        finally:
            for _ in range(3):
                self.cmd_pub.publish(Twist())
                time.sleep(0.02)
            self.escaping = False
            self.escape_lock.release()
        took = round(time.monotonic() - t0, 1)
        if outcome == 'already_free':
            idle = self.idle_escapes
            if idle is not None and time.monotonic() - idle['at'] < 30.0:
                idle['n'] += 1
                idle['at'] = time.monotonic()
            else:
                self.idle_escapes = {'n': 1, 'at': time.monotonic(), 'pose': self.odom}
        else:
            self.idle_escapes = None
        self.boxed_run = self.boxed_run + 1 if outcome == 'boxed' else 0
        if outcome not in ('already_free', 'stopped', 'busy'):
            self.escape_spots.append((time.monotonic(), self.odom))   # an escape that had to move the rover
        task = self.task
        if self.boxed_run >= 3 and task is not None and task['kind'] == 'explore':
            # no room to move at all, three escapes running: this target is not worth waiting for
            self.get_logger().info('no room to move, three times running: giving this edge up')
            self.cancel_nav()
            self.give_up(task, 'boxed in: no room to move')
        if outcome == 'already_free':
            self.get_logger().info(f'escape ({source}): nothing to do, the rover is free '
                                   f'({self.blocked_now()}, {took} s)', throttle_duration_sec=5.0)
            time.sleep(0.4)          # nothing was in the way; don't let the tree spin through its retries
        else:
            self.exp.count('escapes')
            if outcome == 'boxed':
                self.exp.count('boxed_in')
            self.exp.note('escape', source=source, outcome=outcome, took=took, moves=used,
                          context=first[0] if first else self.blocked_now(), pose=self.map_pose)
            self.get_logger().info(f'escape ({source}): {outcome} in {took} s, moves: {", ".join(used) or "none"}')
        if outcome != 'already_free':
            self.judge_last_escape(False)   # needing another escape = the one before didn't do it
        if first and outcome in ('free', 'timeout'):
            self.last_escape = {'context': first[0], 'move': first[1], 'at': time.monotonic(),
                                'pose': self.odom, 'judged': False}
        elif first:
            self.exp.learn(first[0], first[1], False)
        self.progress_anchor = None
        return outcome

    def judge_last_escape(self, worked=None):
        """Did the last escape get the rover going? Yes = it travelled 0.35 m afterwards; no = it
        needed another escape within 8 s, or 8 s passed with the rover still there."""
        last = self.last_escape
        if last is None or last['judged']:
            return
        if worked is None:
            if self.escaping:
                return
            gone = math.hypot(self.odom[0] - last['pose'][0], self.odom[1] - last['pose'][1])
            if gone > 0.35:
                worked = True
            elif time.monotonic() - last['at'] > 8.0:
                worked = False
            else:
                return
        last['judged'] = True
        self.exp.learn(last['context'], last['move'], worked)
        if worked:
            self.exp.count('escapes_worked')

    # ------------------------------------------------------------------ goals

    def on_status(self, msg):
        first = not self.statuses_seen
        self.statuses_seen = True
        before = self.statuses
        now_map = {bytes(st.goal_info.goal_id.uuid).hex(): st.status for st in msg.status_list}
        self.statuses = now_map
        if first:
            return
        others_active = any(s in ACTIVE for s in now_map.values())
        for gid, status in now_map.items():
            if before.get(gid) == status:
                continue
            if status == GoalStatus.STATUS_SUCCEEDED:
                self.goal_done()
            elif status == GoalStatus.STATUS_ABORTED:
                if others_active:
                    continue            # replaced by a newer goal, not a failure
                self.goal_failed()
            elif status == GoalStatus.STATUS_CANCELED:
                if time.monotonic() < self.expect_cancel_until or others_active:
                    continue
                with self.lock:
                    task, self.task = self.task, None
                if task and task['kind'] != 'explore' and not self.exploring:
                    self.event('canceled')

    def goal_done(self):
        with self.lock:
            task = self.task
            if task is None or self.healing:
                return
            self.task = None
        if task['kind'] == 'explore':
            if self.session is not None:
                self.session['result'] = 'reached'
            return
        self.exp.count('goals_reached')
        self.exp.note('goal', kind=task['kind'], outcome='reached', heals=task['heals'])
        if task['kind'] == 'user':
            self.event('reached', heals=task['heals'])
        elif task['kind'] == 'home':
            self.event('home')
            self.set_state('idle', 'auto-map done, back at the start')
        elif task['kind'] == 'mapcheck':
            self.event('map_verified', name=task.get('name', ''))

    def goal_failed(self):
        with self.lock:
            task = self.task
            if task is None or self.healing:
                return                  # explore_lite's goal (it deals with those), or already on it
            self.healing = True
        threading.Thread(target=self.heal, args=(task, 'nav2 gave up'), daemon=True).start()

    def heal(self, task, why):
        """Runs on its own thread: get clear, wipe stale costmap marks, check a route exists, go again."""
        try:
            task['heals'] += 1
            self.set_state('retrying', f'{why}: getting clear and trying again')
            if not self.may_drive():
                return
            self.run_escape(lambda: self.task is not task, float(self.get_parameter('escape_budget_sec').value),
                            source='keeper')
            if self.task is not task or not self.may_drive():
                return
            self.clear_costmaps()
            time.sleep(1.5)             # one costmap update, so the planner sees what is really there
            # getting closer between failures = it is working its way there; reset the count
            pose = self.map_pose
            if pose is not None:
                left = math.hypot(task['pose'].pose.position.x - pose[0], task['pose'].pose.position.y - pose[1])
                if task['best'] is None or left < task['best'] - 0.5:
                    task['best'], task['tries'] = left, 0
            route = self.route_exists(task['pose'])
            if route is False:
                task['no_route'] += 1
                # an auto-map target with no route is simply dropped: there are other edges to go
                # to, and standing there double-checking (10-15 s each) looked like "what now?"
                if task['no_route'] < 2 and task['kind'] != 'explore':
                    time.sleep(3.0)     # a person in a doorway moves on; a wall doesn't
                    if self.task is not task:
                        return
                    self.clear_costmaps()
                    time.sleep(1.5)
                    route = self.route_exists(task['pose'])
                    if route is False:
                        route = self.look_then_route(task)
            if self.task is not task or not self.may_drive():
                return
            if route is False:
                self.give_up(task, 'no route on the map')
                return
            task['no_route'] = 0
            task['tries'] += 1
            limit = 1 if task['kind'] == 'explore' else int(self.get_parameter('goal_retries').value)
            if task['tries'] > limit or task['heals'] > 12:
                self.give_up(task, f'{task["tries"] - 1} tries without getting closer')
                return
            self.exp.count('auto_retries')
            self.exp.note('retry', kind=task['kind'], attempt=task['tries'], why=why, pose=self.map_pose)
            if task['kind'] != 'explore':
                self.event('retrying', attempt=task['tries'], kind=task['kind'])
            self.send_nav(task['pose'])
        finally:
            self.healing = False
            self.progress_anchor = None

    def give_up(self, task, reason):
        with self.lock:
            if self.task is task:
                self.task = None
        if task['kind'] == 'explore':
            if self.session is not None:
                self.session['result'] = 'failed'   # tried again next pass
            self.exp.note('explore', what='target failed', reason=reason, pose=self.map_pose)
            return
        if task['kind'] == 'home' and task.get('home_try', 0) < int(self.get_parameter('home_retries').value) \
                and self.session_start_pose is not None:
            # getting back to the start matters more than one failed attempt: let the map and the
            # costmaps settle, move a little so SLAM re-reads the room, and set off again
            n = task.get('home_try', 0) + 1
            self.exp.note('goal', kind='home', outcome='retry', attempt=n, reason=reason, pose=self.map_pose)
            self.get_logger().warn(f'return to the start failed ({reason}): attempt {n + 1}')

            def again():
                self.set_state('returning', f'trying again to get back to the start ({n + 1})')
                time.sleep(3.0)
                if self.task is not None or self.session is not None or not self.may_drive():
                    return
                self.look(lambda: self.task is None and self.session is None, None)
                self.clear_costmaps()
                time.sleep(1.5)
                if self.task is None and self.session is None and self.may_drive():
                    self.send_task('home', self.session_start_pose, home_try=n)
            threading.Thread(target=again, daemon=True).start()
            return
        self.exp.count('goals_failed')
        self.exp.note('goal', kind=task['kind'], outcome='failed', reason=reason, heals=task['heals'],
                      pose=self.map_pose)
        self.get_logger().warn(f'{task["kind"]} goal given up: {reason}')
        self.event({'user': 'unreachable', 'home': 'home_failed', 'mapcheck': 'map_test_failed'}[task['kind']],
                   reason=reason)
        self.set_state('idle', f'goal given up: {reason}')

    def send_nav(self, pose):
        if not self.nav_client.wait_for_server(timeout_sec=3.0):
            self.get_logger().warn('Nav2 is not answering (navigate_to_pose)')
            return False
        goal = NavigateToPose.Goal()
        goal.pose = pose
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        self.nav_client.send_goal_async(goal)
        return True

    def send_task(self, kind, pose_xyyaw, **extra):
        pose = make_pose(*pose_xyyaw, self.get_clock().now().to_msg())
        with self.lock:
            self.task = dict({'kind': kind, 'pose': pose, 'tries': 0, 'heals': 0, 'best': None,
                              'at': time.monotonic(), 'no_route': 0}, **extra)
            self.healing = False
        self.progress_anchor = None
        self.set_planner('MappedOnly' if kind == 'explore' else 'GridBased')
        time.sleep(0.1)                    # Nav2 reads the choice when the goal starts
        return self.send_nav(pose)

    def set_planner(self, name):
        """Which planner Nav2's tree uses for the next goal (its PlannerSelector listens here)."""
        self.planner_now = name
        self.planner_pub.publish(String(data=name))

    # ------------------------------------------------------------------ auto-map

    def on_explore_running(self, msg):
        running = bool(msg.data)
        if running == self.exploring:
            return
        self.exploring = running
        if running and self.session is None:
            if self.map_pose is None:
                self.get_logger().warn('auto-map started before the map pose is known: no return to start')
            self.session = {'start': self.map_pose, 'pass': 1, 'known': self.known_cells(),
                            'empty_passes': 0, 't0': time.monotonic(), 'finishing': False, 'result': None}
            self.session_start_pose = self.map_pose
            self.task = None
            self.idle_since = None
            self.exp.note('explore', what='start', pose=self.map_pose)
            if self.builtin_explorer():
                threading.Thread(target=self.explore_loop, args=(self.session,), daemon=True).start()
        elif not running and self.session is not None and not self.session['finishing'] \
                and not self.session.get('restarting'):
            self.exp.note('explore', what='stopped by the user', passes=self.session['pass'])
            self.session = None     # switched off in the GUI (or manual took over)
            if self.task is not None and self.task['kind'] == 'explore':
                self.task = None
                self.cancel_nav()

    def builtin_explorer(self):
        return str(self.get_parameter('explorer').value) == 'builtin'

    def frontiers_now(self):
        m, pose = self.map_msg, self.map_pose
        if m is None or pose is None:
            return None, 0, 0.0025
        found, known = find_frontiers(m.data, m.info.width, m.info.height, m.info.resolution,
                                      (m.info.origin.position.x, m.info.origin.position.y), pose,
                                      float(self.get_parameter('explore_min_frontier').value),
                                      float(self.get_parameter('explore_clearance').value))
        return found, known, m.info.resolution ** 2

    def explore_loop(self, session):
        """Auto-map, built in. Repeats: find the unexplored edges the rover can reach on the map,
        drive to the nearest, look again. Compared with explore_lite:
          - a target that failed is tried again in the next pass instead of being crossed off for
            good; a pass ends when every edge left has failed once; a new pass starts only if the
            map grew during the last one;
          - an edge right next to the rover is not sent to Nav2 (Nav2 would answer "arrived"
            without moving, the loop explore_lite gets caught in): the rover turns / rolls a little
            so SLAM takes new scans, and an edge that is still there after 3 looks is a sliver the
            LiDAR can't fill, and is left alone;
          - a target is dropped the moment its edge disappears from the map (seen from a distance);
          - done = no reachable edge left. Then: back to the start."""
        t_wait = time.monotonic()
        while not self.may_drive() and time.monotonic() - t_wait < 4.0:
            time.sleep(0.2)             # "auto" arrives on another topic, a moment after "explore on"
        ignore = []                     # slivers: (x, y)
        failed = {}                     # 0.5 m bucket -> failures this pass
        looked = {}
        first_look = {}
        none_seen = 0
        arrived = {}                    # 0.5 m bucket -> times reached with the edge still there
        tries = {}                      # 0.5 m bucket -> failures over all passes

        def bucket(f):
            return (round(f['x'] * 2), round(f['y'] * 2))

        self.look(lambda: self.session is session, None)        # SLAM needs movement before it has more than a patch of map
        while self.session is session and self.may_drive() and rclpy.ok():
            found, known, cell_area = self.frontiers_now()
            pose = self.map_pose
            if found is None or pose is None:
                time.sleep(1.0)
                continue
            real = [f for f in found if all(math.hypot(f['x'] - ix, f['y'] - iy) > 0.4 for ix, iy in ignore)]
            radius = float(self.get_parameter('explore_radius').value)
            if radius > 0.0 and session['start'] is not None:
                real = [f for f in real if math.hypot(f['x'] - session['start'][0], f['y'] - session['start'][1]) <= radius]
            limit = float(self.get_parameter('explore_max_minutes').value) * 60.0
            if limit > 0.0 and time.monotonic() - session['t0'] > limit:
                # an area with no walls round it never runs out of edges: call it a day and go back
                self.get_logger().info(f'auto-map: {limit / 60.0:.0f} min limit reached, {len(real)} edge(s) left')
                self.finish_explore(session, len(real))
                return
            todo = [f for f in real if failed.get(bucket(f), 0) < 1]
            if real:
                none_seen = 0
            elif none_seen < 3:
                # "no edge anywhere" on one reading of the map is not proof: SLAM may be a few
                # seconds behind, or the rover's own cell isn't marked free yet (the search walks
                # out from it). In the simulator this ended auto-map with one room of two mapped.
                # Turn, wait for a fresh map, ask again; three empty answers in a row = done.
                none_seen += 1
                self.set_state('exploring', 'no unexplored edge in sight: checking again')
                self.look(lambda: self.session is session, None)
                time.sleep(3.0)
                continue
            if not todo:
                grew = (known - session['known']) * cell_area
                self.exp.note('explore', what='pass done', n=session['pass'], frontiers_left=len(real),
                              grew_m2=round(grew, 1))
                self.get_logger().info(f'auto-map pass {session["pass"]} done: {len(real)} unexplored edge(s) '
                                       f'left that failed, map grew {grew:.1f} m2')
                if real and grew <= 0.5 and time.monotonic() - session['t0'] < 240.0:
                    # edges left, yet the map hasn't grown at all: SLAM is behind (it was up to a
                    # minute behind in the simulator), not "nothing to find". Never quit on that:
                    # move a little, give it time, look at the map again.
                    self.set_state('exploring', 'the map is not growing yet: waiting for SLAM')
                    failed.clear()
                    looked.clear()
                    first_look.clear()
                    self.look(lambda: self.session is session, None)
                    time.sleep(5.0)
                    continue
                if real and grew > 0.5 and session['pass'] < int(self.get_parameter('explore_max_passes').value):
                    session['pass'] += 1
                    session['known'] = known
                    failed.clear()
                    self.clear_costmaps()
                    self.event('explore_pass', n=session['pass'], left=len(real))
                    continue
                self.finish_explore(session, len(real))
                return
            f = min(todo, key=lambda f: math.hypot(f['gx'] - pose[0], f['gy'] - pose[1]) - 0.3 * min(f['size'], 3.0))
            dist = math.hypot(f['gx'] - pose[0], f['gy'] - pose[1])
            if dist < 0.6:
                # right here already. Only a short edge that survives 3 looks, each followed by a
                # fresh map, is written off as a sliver; a long one is the room still opening up.
                # SLAM can run 20 s behind (seen in the simulator), so no edge is judged in under 45 s
                first_look.setdefault(bucket(f), time.monotonic())
                patient = time.monotonic() - first_look[bucket(f)] > float(self.get_parameter('explore_patience_sec').value)
                if patient and looked.get(bucket(f), 0) >= 2 and f['size'] < 1.0:
                    ignore.append((f['x'], f['y']))
                    self.get_logger().info(f'auto-map: edge at ({f["x"]:.1f}, {f["y"]:.1f}), {f["size"]:.1f} m, '
                                           'still there after 2 looks from next to it: a wall or a sliver, closed off')
                    continue
                if patient and looked.get(bucket(f), 0) >= 4:
                    ignore.append((f['x'], f['y']))
                    self.get_logger().info(f'auto-map: edge at ({f["x"]:.1f}, {f["y"]:.1f}) not filling in: closed off')
                    continue
                if self.look(lambda: self.session is session, (f['x'], f['y'])):
                    looked[bucket(f)] = looked.get(bucket(f), 0) + 1
                continue
            # ask the planner before sending: an edge it has no route to (inside the costmap's
            # safety margin, behind something) is skipped in a fraction of a second, instead of
            # Nav2 trying, failing and recovering first. It gets another chance in the next pass.
            goal_pose = make_pose(f['gx'], f['gy'], 0.0, self.get_clock().now().to_msg())
            if self.route_exists(goal_pose, wait=3.0, planner='MappedOnly') is False:
                failed[bucket(f)] = 1
                self.exp.note('explore', what='target skipped', reason='no route', pose=self.map_pose)
                continue
            session['result'] = None
            self.set_state('exploring', f'pass {session["pass"]}: {len(todo)} unexplored edge(s) to go, '
                                        f'nearest {dist:.1f} m away')
            self.send_task('explore', (f['gx'], f['gy'], math.atan2(f['y'] - f['gy'], f['x'] - f['gx'])))
            t0 = last_check = time.monotonic()
            while self.session is session and session['result'] is None and rclpy.ok():
                time.sleep(0.5)
                now = time.monotonic()
                if now - last_check > 3.0 and not self.escaping and not self.healing:
                    last_check = now
                    again, _, _ = self.frontiers_now()
                    if again is not None and all(math.hypot(g['x'] - f['x'], g['y'] - f['y']) > 0.6 for g in again):
                        session['result'] = 'seen'      # mapped from here: no need to drive there
                if now - t0 > 180.0:
                    session['result'] = 'failed'
            self.set_planner('GridBased')      # between targets a person's click must find the open planner
            if self.session is not session:
                return
            if session['result'] in ('seen', 'failed') and self.task is not None and self.task['kind'] == 'explore':
                self.task = None
                self.cancel_nav()
                time.sleep(0.3)
            self.get_logger().info(f'auto-map: edge at ({f["x"]:.1f}, {f["y"]:.1f}), {f["size"]:.1f} m: '
                                   f'{session["result"]}')
            if session['result'] == 'failed':
                failed[bucket(f)] = failed.get(bucket(f), 0) + 1
                tries[bucket(f)] = tries.get(bucket(f), 0) + 1
                if self.retreated_at > t0 or self.boxed_run >= 3 or tries[bucket(f)] >= 2:
                    # it had to back out, sat with no room to move, or failed twice: that way is
                    # shut. Not offered again this session (before: tried again every pass).
                    ignore.append((f['x'], f['y']))
                    self.get_logger().info(f'auto-map: edge at ({f["x"]:.1f}, {f["y"]:.1f}) closed off: no way through')
                    self.event('explore_closed', x=round(f['x'], 2), y=round(f['y'], 2))
            elif session['result'] == 'reached':
                # got there twice and the edge is still on the map: the LiDAR can't fill it from
                # that spot. Leave it for the next pass instead of driving to it ten times over.
                arrived[bucket(f)] = arrived.get(bucket(f), 0) + 1
                if arrived[bucket(f)] >= 2:
                    failed[bucket(f)] = 1
                    self.get_logger().info(f'auto-map: edge at ({f["x"]:.1f}, {f["y"]:.1f}) not filling in from there')
        if self.session is session:     # stopped being allowed to drive (stop button)
            self.session = None

    def look(self, alive, toward):
        """Move a little (up to ~0.5 m or ~40 deg) so SLAM takes new scans: it only adds one after
        0.5 m or 0.5 rad of movement. `toward` = a map point to head for, None = the widest opening.
        -> True when the rover moved and a newer map has arrived since."""
        start, t0 = self.odom, time.monotonic()
        map_before = self.map_at
        aim = None
        previous = None
        while rclpy.ok() and alive() and self.may_drive() and time.monotonic() - t0 < 5.0:
            pts = self.points(max_age=0.6)
            if pts is None:
                time.sleep(0.2)
                continue
            pose = self.map_pose
            if toward is not None and pose is not None and math.hypot(toward[0] - pose[0], toward[1] - pose[1]) > 0.3:
                target = E.to_frame(toward[0], toward[1], pose)
            else:
                if aim is None:
                    way = E.widest_opening(pts, reach=2.5)
                    aim = start[2] + (way if way is not None else 0.0)
                target = E.to_frame(start[0] + 1.5 * math.cos(aim), start[1] + 1.5 * math.sin(aim), self.odom)
            name, _ = E.choose(pts, target, previous=previous)
            if name is None:
                break
            previous = name
            cmd = Twist()
            cmd.linear.x, cmd.angular.z = E.MOVES[name]
            self.cmd_pub.publish(cmd)
            if math.hypot(self.odom[0] - start[0], self.odom[1] - start[1]) > 0.55 \
                    or abs(E.wrap(self.odom[2] - start[2])) > 0.7:
                break
            time.sleep(0.1)
        for _ in range(3):
            self.cmd_pub.publish(Twist())
            time.sleep(0.02)
        moved = math.hypot(self.odom[0] - start[0], self.odom[1] - start[1]) > 0.2 \
            or abs(E.wrap(self.odom[2] - start[2])) > 0.3
        t1 = time.monotonic()           # SLAM publishes a new map every 5 s: wait for the next one
        while alive() and self.map_at == map_before and time.monotonic() - t1 < 7.0:
            time.sleep(0.2)
        time.sleep(0.3)
        return moved and self.map_at != map_before

    def known_cells(self):
        m = self.map_msg
        return sum(1 for v in m.data if v >= 0) if m is not None else 0

    def on_explore_status(self, msg):
        self.explore_state = msg.status
        session = self.session
        if session is None or session['finishing'] or session.get('deciding') or self.builtin_explorer():
            return
        if msg.status == ExploreStatus.EXPLORATION_COMPLETE and self.exploring:
            session['deciding'] = True
            threading.Thread(target=self.explore_pass_done, args=(session,), daemon=True).start()

    def explore_pass_done(self, session):
        """explore_lite says it has nothing left. Check the map ourselves before believing it."""
        try:
            time.sleep(1.0)
            m, pose = self.map_msg, self.map_pose
            if m is None or pose is None:
                left, known = 0, 0
            else:
                left, known = reachable_frontiers(
                    m.data, m.info.width, m.info.height, m.info.resolution,
                    (m.info.origin.position.x, m.info.origin.position.y), pose,
                    float(self.get_parameter('explore_min_frontier').value))
            grew = known - session['known']
            cell_area = (m.info.resolution ** 2) if m is not None else 0.0025
            session['empty_passes'] = 0 if grew * cell_area > 0.5 else session['empty_passes'] + 1
            self.exp.note('explore', what='pass done', n=session['pass'], frontiers_left=left,
                          grew_m2=round(grew * cell_area, 1))
            self.get_logger().info(f'auto-map pass {session["pass"]} done: {left} unexplored edge(s) still '
                                   f'reachable, map grew {grew * cell_area:.1f} m2')
            if self.session is not session or not self.may_drive():
                return
            more = (left > 0 and session['empty_passes'] < 2
                    and session['pass'] < int(self.get_parameter('explore_max_passes').value))
            if more:
                session['pass'] += 1
                session['known'] = known
                session['restarting'] = True
                self.clear_costmaps()
                self.event('explore_pass', n=session['pass'], left=left)
                self.set_state('exploring', f'pass {session["pass"]}: {left} unexplored edge(s) left')
                self.explore_ctl_pub.publish(String(data='restart'))
                time.sleep(4.0)
                session['restarting'] = False
                return
            self.finish_explore(session, left)
        finally:
            session['deciding'] = False

    def finish_explore(self, session, left):
        session['finishing'] = True
        self.explore_toggle_pub.publish(Bool(data=False))
        self.exp.note('explore', what='done', passes=session['pass'], frontiers_left=left,
                      minutes=round((time.monotonic() - session['t0']) / 60.0, 1))
        self.event('explored', left=left, passes=session['pass'],
                   closed=left == 0, returning=bool(self.get_parameter('return_home').value and session['start']))
        self.session = None
        time.sleep(1.5)                 # explore_lite cancels its goals as it stops; let that pass
        if self.get_parameter('return_home').value and session['start'] is not None and self.may_drive():
            self.set_state('returning', 'auto-map done: driving back to the start')
            self.clear_costmaps()
            self.send_task('home', session['start'])
        else:
            self.set_state('idle', 'auto-map done')

    def nudge(self, session):
        """Auto-map is on but the rover stands still. The usual cause, seen in the simulator: the
        map is still tiny (SLAM only adds a scan after 0.5 m or ~30 deg of movement), so the nearest
        unexplored edge is right next to the rover, closer than Nav2's "arrived" distance (0.25 m).
        Nav2 reports "reached" without moving, explore_lite picks the same edge again, for ever.
        Cure: pause explore_lite, drive ~0.7 m towards the widest opening (turning as needed), which
        gives SLAM new scans and pushes the edge away, then let explore_lite carry on."""
        try:
            self.explore_resume_pub.publish(Bool(data=False))
            time.sleep(0.5)
            self.set_state('exploring', 'standing still: moving on to see more')
            self.exp.note('explore', what='nudge', pose=self.map_pose)
            start, t0 = self.odom, time.monotonic()
            aim = None
            previous = None
            while rclpy.ok() and self.session is session and self.may_drive() and time.monotonic() - t0 < 6.0:
                pts = self.points(max_age=0.6)
                if pts is None:
                    break
                turned = E.wrap(self.odom[2] - start[2])
                if aim is None:
                    way = E.widest_opening(pts, reach=2.5)
                    aim = way if way is not None else 0.0
                # a point 1.5 m out in the direction first chosen, as seen from where the rover is now
                c, s_ = math.cos(start[2]), math.sin(start[2])
                wx = start[0] + 1.5 * math.cos(start[2] + aim)
                wy = start[1] + 1.5 * math.sin(start[2] + aim)
                target = E.to_frame(wx, wy, self.odom)
                name, _ = E.choose(pts, target, previous=previous)
                if name is None:
                    break
                previous = name
                cmd = Twist()
                cmd.linear.x, cmd.angular.z = E.MOVES[name]
                self.cmd_pub.publish(cmd)
                if math.hypot(self.odom[0] - start[0], self.odom[1] - start[1]) > 0.7 or abs(turned) > 2.5:
                    break
                time.sleep(0.1)
            for _ in range(3):
                self.cmd_pub.publish(Twist())
                time.sleep(0.02)
            time.sleep(1.0)             # SLAM takes the new scans in
        finally:
            if self.session is session:
                self.explore_resume_pub.publish(Bool(data=True))
            self.explore_anchor = None
            self.nudging = False

    # ------------------------------------------------------------------ loaded maps

    def on_maps_state(self, msg):
        try:
            last = json.loads(msg.data).get('last') or {}
        except ValueError:
            return
        if last.get('op') not in ('load', 'locate') or not last.get('ok') or last.get('at', 0) <= self.maps_last_at:
            return
        self.maps_last_at = last['at']
        threading.Thread(target=self.check_loaded_map, args=(last,), daemon=True).start()

    def check_loaded_map(self, last):
        """Does what the LiDAR sees fit the loaded map at the rover's supposed position?"""
        asked = time.monotonic()
        while time.monotonic() - asked < 12.0 and self.map_at < asked + 1.0:
            time.sleep(0.5)             # the loaded map arrives on /map a few seconds after the load
        time.sleep(3.0)                 # a few scans for slam_toolbox to settle on the spot
        m, pose, pts = self.map_msg, self.map_pose, self.points(max_age=2.0)
        if m is None or pose is None or pts is None:
            return
        score, n = E.scan_map_agreement(pts, pose, m.data, m.info.width, m.info.height, m.info.resolution,
                                        (m.info.origin.position.x, m.info.origin.position.y))
        ok = n >= 30 and score >= float(self.get_parameter('map_check_min').value)
        parked = last.get('parked')
        away = (math.hypot(parked[0] - pose[0], parked[1] - pose[1]) if parked else 0.0)
        self.exp.note('map_check', name=last.get('name'), op=last['op'], score=round(score, 2), ok=ok,
                      away=round(away, 2))
        self.get_logger().info(f'map check ({last.get("name")}): {score:.0%} of {n} LiDAR points fit the map'
                               f' -> {"fits" if ok else "does NOT fit: the rover is somewhere else"}')
        test = None
        if ok and parked and away > 0.6:
            test = {'name': last.get('name', ''), 'pose': parked, 'until': time.monotonic() + 180.0}
        self.event('map_check', ok=ok, score=round(score, 2), name=last.get('name', ''),
                   will_test=bool(test), need_auto=bool(test) and self.mode != 'auto')
        if test:
            if self.may_drive():
                self.start_map_test(test)
            else:
                self.pending_map_test = test    # starts when the user switches to auto

    def start_map_test(self, test):
        self.set_state('driving', f'map test: driving to where {test["name"]} was saved')
        self.event('map_test', name=test['name'])
        self.send_task('mapcheck', test['pose'], name=test['name'])

    def wake_slam(self):
        """No map position yet: if slam_toolbox is sitting unconfigured or inactive, push it on."""
        try:
            state = self.call(self.slam_state, GetState.Request(), wait=2.0)
            if state is None:
                return
            sid = state.current_state.id
            if sid == LifecycleState.PRIMARY_STATE_UNCONFIGURED:
                self.get_logger().warn('slam_toolbox is stuck unconfigured: configuring and activating it')
                self.call(self.slam_change, ChangeState.Request(transition=Transition(id=Transition.TRANSITION_CONFIGURE)), wait=10.0)
                time.sleep(1.0)
                sid = LifecycleState.PRIMARY_STATE_INACTIVE
            if sid == LifecycleState.PRIMARY_STATE_INACTIVE:
                self.get_logger().warn('slam_toolbox is inactive: activating it')
                self.call(self.slam_change, ChangeState.Request(transition=Transition(id=Transition.TRANSITION_ACTIVATE)), wait=10.0)
                self.exp.note('heal', what='slam_toolbox activated')
        finally:
            self.slam_busy = False

    # ------------------------------------------------------------------ the 2 Hz watch

    def tick(self):
        now = time.monotonic()
        if self.map_pose is None and now - self.started > 25.0 and now - self.slam_checked > 10.0 \
                and not self.slam_busy:
            self.slam_checked = now
            self.slam_busy = True
            threading.Thread(target=self.wake_slam, daemon=True).start()
        self.judge_last_escape()
        task, session = self.task, self.session

        # --- a goal, but the rover isn't getting anywhere
        if task is not None and not self.healing and not self.escaping and self.may_drive():
            a = self.progress_anchor
            if a is None or math.hypot(self.odom[0] - a[0], self.odom[1] - a[1]) > 0.15 \
                    or abs(E.wrap(self.odom[2] - a[2])) > 0.5:
                self.progress_anchor = (*self.odom, now)
            elif now - a[3] > float(self.get_parameter('stall_sec').value):
                self.progress_anchor = (*self.odom, now)
                with self.lock:
                    if self.task is task and not self.healing:
                        self.healing = True
                        self.exp.count('stalls')
                        self.exp.note('stall', blocked=self.blocked_now(), nav_active=self.nav_active(),
                                      pose=self.map_pose)
                        self.cancel_nav()
                        threading.Thread(target=self.heal, args=(task, 'not moving'), daemon=True).start()
        else:
            self.progress_anchor = None

        # --- auto-map on, but explore_lite has gone quiet without saying it finished
        if session is not None and self.exploring and not session['finishing'] and self.may_drive() \
                and not session.get('deciding') and not session.get('restarting') and not self.builtin_explorer():
            if self.nav_active() or self.escaping or self.nudging:
                self.idle_since = None
            else:
                self.idle_since = self.idle_since or now
                if now - self.idle_since > 20.0:
                    self.idle_since = None
                    session['deciding'] = True
                    self.get_logger().info('auto-map: explore_lite idle for 20 s, checking the map')
                    threading.Thread(target=self.explore_pass_done, args=(session,), daemon=True).start()

        # --- auto-map on, goals coming and going, but the rover isn't moving
        if session is not None and self.exploring and not session['finishing'] and self.may_drive() \
                and not session.get('deciding') and not session.get('restarting') and not self.nudging \
                and not self.builtin_explorer():
            a = self.explore_anchor
            if a is None or self.escaping or math.hypot(self.odom[0] - a[0], self.odom[1] - a[1]) > 0.25 \
                    or abs(E.wrap(self.odom[2] - a[2])) > 0.5:
                self.explore_anchor = (*self.odom, now)
            elif now - a[3] > 8.0:
                self.nudging = True
                threading.Thread(target=self.nudge, args=(session,), daemon=True).start()
        elif not self.nudging:
            self.explore_anchor = None

        # --- what the GUI shows
        if not self.escaping and not self.healing:
            if self.mode != 'auto':
                self.set_state('idle')
            elif session is not None and self.state not in ('exploring', 'returning'):
                self.set_state('exploring', f'pass {session["pass"]}')
            elif session is None and task is not None and self.state not in ('driving', 'returning'):
                self.set_state('returning' if task['kind'] == 'home' else 'driving')
            elif session is None and task is None and self.state != 'idle':
                self.set_state('idle', self.detail if self.state == 'idle' else '')
        out = {'state': self.state, 'detail': self.detail, 'task': task['kind'] if task else None,
               'tries': task['tries'] if task else 0, 'pass': session['pass'] if session else 0}
        pts = self.points()
        if pts is not None:
            z = E.zones(pts)
            out['refused'] = [k for k, v in z.items() if v]     # moves collision_monitor refuses now
            out['clear'] = round(E.clearance(pts), 2)
            # the safety check is holding the rover but the LiDAR shows nothing in its zones:
            # then it is another sensor (camera obstacles, ultrasonic) or stale data
            out['held_by_other_sensor'] = bool(self.safety.get('blocked')) and not any(z.values())
        self.status_pub.publish(String(data=json.dumps(out)))

    def publish_experience(self):
        self.exp_pub.publish(String(data=json.dumps(self.exp.summary())))


def main():
    rclpy.init()
    node = Autonomy()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.cmd_pub.publish(Twist())
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
