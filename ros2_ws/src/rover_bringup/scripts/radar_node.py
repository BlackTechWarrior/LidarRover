#!/usr/bin/env python3
"""HLK-LD2450 radar -> people on the map. Optional: full_rover.launch.py radar:=true.

Publishes
    /radar/targets  geometry_msgs/PoseArray, frame 'radar' (x forward out of the face, y left),
                    every confirmed track, 10 Hz
    /radar/people   geometry_msgs/PoseArray, frame 'map', the same tracks placed on the SLAM map,
                    only while the rover is standing still (empty while it moves)
    /radar/status   std_msgs/String JSON: connected, port, still, hz, count, error

A dot has to earn its place (false dots were common on 11/11: lights, the chassis still rocking):
  - the radar must report it 5 frames in a row (0.5 s), not 2;
  - the rover must have been still for 1.5 s;
  - it must be 0.4-6 m away (closer than 0.4 m is the rover's own front end);
  - the LiDAR must see something within 0.5 m of that spot. A person has legs, and the LiDAR sees
    legs; a radar reflection off a light fitting or a wall has nothing standing there.
    (lidar_check:=false shows unconfirmed ones too, e.g. to watch through a thin partition.)
What fails a test is counted as "ghosts" on /radar/status. The radar never stops or steers the
rover: nothing in the drive chain listens to it.

Why only when still: the radar reports MOVING targets. When the rover moves, every wall and chair
moves relative to the radar and shows up as a "person". So the map dots are a sentry view: park,
wait ~1 s, and anyone walking around appears.

The radar talks to the Pi through a USB-serial adapter at 256000 baud; the parsing, tracker and
adapter handling are radar/ld2450.py (the same file the desktop viewer uses). Unplugged or not
found, this node keeps retrying every few seconds and reports why on /radar/status; nothing else
on the rover depends on it.
"""
import json
import math
import os
import sys
import threading
import time

# ld2450.py is installed next to this script (the install dir, not the symlink target)
sys.path.insert(0, os.path.dirname(os.path.abspath(sys.argv[0])))
import ld2450  # noqa: E402

import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.executors import ExternalShutdownException  # noqa: E402
from rclpy.time import Time  # noqa: E402
from rclpy.duration import Duration  # noqa: E402
from geometry_msgs.msg import Pose, PoseArray  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from sensor_msgs.msg import LaserScan  # noqa: E402
from rclpy.qos import qos_profile_sensor_data  # noqa: E402
from tf2_ros import Buffer, TransformListener  # noqa: E402


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def stands_out(ranges, angle_min, angle_inc, dist, bearing, reach=0.4, max_width=0.9, gap=0.25):
    """Is there a free-standing thing for the LiDAR where the radar puts a target? (LiDAR frame.)

    The radar also reports strong still reflections: a room corner, a flat wall square on, a metal
    cabinet. "Some LiDAR point within half a metre" (the check until 11/12) let all of those
    through, because the wall IS there. A person is different for the LiDAR: a narrow group of
    points (legs, a body) with the room visible further away on both sides of it. So:
      - find the LiDAR points at about the target's distance in its direction,
      - grow them into one continuous surface (neighbouring beams within 15 cm),
      - a person-sized thing is at most `max_width` wide and the beams just past both its ends
        land at least `gap` further away (or on nothing).
    A wall, a corner or a cabinet front is one long surface: no. Someone leaning on a wall: also
    no, they can't be told from the wall here."""
    n = len(ranges)
    if n == 0 or angle_inc <= 0.0:
        return False

    def rng(i):
        r = ranges[i % n]
        return r if (r == r and 0.05 < r < 50.0) else float('inf')
    half = math.asin(min(1.0, reach / max(dist, reach)))
    centre = int(round((bearing - angle_min) / angle_inc))
    span = int(half / angle_inc) + 1
    best = None
    for i in range(centre - span, centre + span + 1):
        r = rng(i)
        if abs(r - dist) < reach and (best is None or abs(i - centre) < abs(best - centre)):
            best = i
    if best is None:
        return False
    lo = hi = best
    limit = int(math.radians(60.0) / angle_inc)          # a surface wider than this is a wall anyway
    while best - lo < limit and abs(rng(lo - 1) - rng(lo)) < 0.15:
        lo -= 1
    while hi - best < limit and abs(rng(hi + 1) - rng(hi)) < 0.15:
        hi += 1
    near = min(rng(i) for i in range(lo, hi + 1))
    if (hi - lo + 1) * angle_inc * near > max_width:
        return False
    # past each end: within the next 3 degrees the room must show clearly further away. Not just
    # the very next beam: a person's other leg sits right beside the first, a little further off,
    # and a beam on the edge of a thing often reads half-way.
    look = max(2, int(math.radians(3.0) / angle_inc))
    left = max(rng(hi + k) for k in range(1, look + 1))
    right = max(rng(lo - k) for k in range(1, look + 1))
    return left - near >= gap and right - near >= gap


class RadarNode(Node):
    def __init__(self):
        super().__init__('radar_node')
        self.declare_parameter('port', 'auto')
        self.declare_parameter('lidar_port', '/dev/ttyUSB0')  # never open this one
        self.declare_parameter('flip_x', False)          # mirror left/right
        self.declare_parameter('frame_id', 'radar')
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('confirm', 5)             # frames in a row before a target counts (was 2)
        self.declare_parameter('hold', 3.0)              # s a track is kept after the radar drops it
        self.declare_parameter('still_linear', 0.02)     # m/s: slower than this counts as stopped
        self.declare_parameter('still_angular', 0.03)    # rad/s
        self.declare_parameter('still_settle', 1.5)      # s stopped before dots show (was 1.0)
        self.declare_parameter('min_range', 0.4)         # m from the radar; nearer = the rover itself
        self.declare_parameter('max_range', 6.0)
        self.declare_parameter('lidar_check', True)      # a dot needs LiDAR points near it
        self.declare_parameter('lidar_match', 0.5)       # m
        self.declare_parameter('lidar_shape', True)      # the LiDAR must see a free-standing thing there, not a wall

        self.lock = threading.Lock()
        self.tracker = ld2450.Tracker(confirm=int(self.get_parameter('confirm').value),
                                      hold=float(self.get_parameter('hold').value))
        self.rate = ld2450.Rate()
        self.radar = None
        self.port = None
        self.error = 'starting'
        self.moving_until = time.monotonic() + 1e9  # unknown until /odom arrives
        self.odom_seen = False

        self.targets_pub = self.create_publisher(PoseArray, '/radar/targets', 10)
        self.people_pub = self.create_publisher(PoseArray, '/radar/people', 10)
        self.status_pub = self.create_publisher(String, '/radar/status', 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.scan = None
        self.scan_at = 0.0
        self.ghosts = 0
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_timer(0.1, self.publish)
        self.create_timer(1.0, self.publish_status)

        self.running = True
        threading.Thread(target=self.read_loop, daemon=True).start()

    # ---------------------------------------------------------------- serial side (thread)

    def pick_port(self):
        want = str(self.get_parameter('port').value)
        if want and want != 'auto':
            return want
        from serial.tools import list_ports
        lidar = os.path.realpath(str(self.get_parameter('lidar_port').value))
        found = [p.device for p in list_ports.comports()
                 if (p.vid, p.pid) in ld2450.ADAPTERS and os.path.realpath(p.device) != lidar]
        if len(found) == 1:
            return found[0]
        if not found:
            raise ld2450.RadarError('no USB-serial adapter besides the LiDAR (is the radar plugged in?)')
        raise ld2450.RadarError(f'several adapters besides the LiDAR ({", ".join(found)}): set radar_port')

    def read_loop(self):
        while self.running:
            try:
                port = self.pick_port()
                radar = ld2450.LD2450(port)
                radar.setup(multi=True)
                with self.lock:
                    self.radar, self.port, self.error = radar, port, ''
                self.get_logger().info(f'LD2450 on {port} ({radar.info})')
                while self.running:
                    for targets in radar.poll():
                        with self.lock:
                            self.tracker.update(targets)
                            self.rate.tick()
            except Exception as e:  # unplugged, wrong port, no answer: report and retry
                with self.lock:
                    if self.radar is not None:
                        try:
                            self.radar.ser.close()
                        except Exception:
                            pass
                    self.radar = None
                    if str(e) != self.error:
                        self.get_logger().warn(f'radar: {e}; retrying')
                    self.error = str(e)
                time.sleep(3.0)

    # ---------------------------------------------------------------- ROS side

    def on_odom(self, msg: Odometry):
        self.odom_seen = True
        v = abs(msg.twist.twist.linear.x)
        w = abs(msg.twist.twist.angular.z)
        if v > float(self.get_parameter('still_linear').value) or \
                w > float(self.get_parameter('still_angular').value):
            self.moving_until = time.monotonic() + float(self.get_parameter('still_settle').value)
        elif self.moving_until > time.monotonic() + 1e6:
            self.moving_until = time.monotonic()  # first message, and already still

    def on_scan(self, msg):
        self.scan, self.scan_at = msg, time.monotonic()

    def lidar_sees(self, pts):
        """For each radar point (radar frame): is there something there for the LiDAR too?
        No fresh scan or no transform -> True for all (don't hide people because the check can't run)."""
        scan = self.scan
        if scan is None or time.monotonic() - self.scan_at > 1.0 or not pts:
            return [True] * len(pts)
        try:
            tf = self.tf_buffer.lookup_transform(scan.header.frame_id, str(self.get_parameter('frame_id').value),
                                                 Time(), timeout=Duration(seconds=0.0))
        except Exception:
            return [True] * len(pts)
        tx, ty = tf.transform.translation.x, tf.transform.translation.y
        yaw = yaw_of(tf.transform.rotation)
        c, s = math.cos(yaw), math.sin(yaw)
        reach = float(self.get_parameter('lidar_match').value)
        shape = bool(self.get_parameter('lidar_shape').value)
        out = []
        for x, y in pts:
            lx, ly = tx + c * x - s * y, ty + s * x + c * y      # the radar point in the LiDAR's frame
            dist, bearing = math.hypot(lx, ly), math.atan2(ly, lx)
            if shape:
                out.append(stands_out(scan.ranges, scan.angle_min, scan.angle_increment, dist, bearing))
                continue
            half = math.asin(min(1.0, reach / max(dist, reach)))  # beams that pass within `reach` of it
            i0 = int((bearing - half - scan.angle_min) / scan.angle_increment)
            i1 = int((bearing + half - scan.angle_min) / scan.angle_increment) + 1
            n = len(scan.ranges)
            hits = 0
            for i in range(i0, i1 + 1):
                r = scan.ranges[i % n]
                if abs(r - dist) < reach:            # False for inf / nan
                    hits += 1
                    if hits >= 2:
                        break
            out.append(hits >= 2)
        return out

    def still(self):
        return self.odom_seen and time.monotonic() >= self.moving_until

    def publish(self):
        with self.lock:
            tracks = self.tracker.tracks()
        flip = -1.0 if bool(self.get_parameter('flip_x').value) else 1.0
        # radar: y out of the face, x sideways (+x to the radar's right as seen from behind it)
        # ROS radar frame: x forward, y left
        pts = [(t.target.y, -flip * t.target.x) for t in tracks]

        now = self.get_clock().now().to_msg()
        local = PoseArray()
        local.header.stamp = now
        local.header.frame_id = str(self.get_parameter('frame_id').value)
        local.poses = [self.pose(x, y) for x, y in pts]
        self.targets_pub.publish(local)

        people = PoseArray()
        people.header.stamp = now
        people.header.frame_id = str(self.get_parameter('map_frame').value)
        self.ghosts = 0
        if pts and self.still():
            lo, hi = float(self.get_parameter('min_range').value), float(self.get_parameter('max_range').value)
            in_range = [p for p in pts if lo <= math.hypot(*p) <= hi]
            seen = self.lidar_sees(in_range) if self.get_parameter('lidar_check').value else [True] * len(in_range)
            real = [p for p, ok in zip(in_range, seen) if ok]
            self.ghosts = len(pts) - len(real)
            pts = real
        if pts and self.still():
            try:
                tf = self.tf_buffer.lookup_transform(people.header.frame_id, local.header.frame_id,
                                                     Time(), timeout=Duration(seconds=0.0))
                tx, ty = tf.transform.translation.x, tf.transform.translation.y
                yaw = yaw_of(tf.transform.rotation)
                c, s = math.cos(yaw), math.sin(yaw)
                people.poses = [self.pose(tx + c * x - s * y, ty + s * x + c * y) for x, y in pts]
            except Exception:
                pass  # no map yet
        self.people_pub.publish(people)

    @staticmethod
    def pose(x, y):
        p = Pose()
        p.position.x = float(x)
        p.position.y = float(y)
        p.orientation.w = 1.0
        return p

    def publish_status(self):
        with self.lock:
            st = {
                'connected': self.radar is not None,
                'port': self.port,
                'error': self.error,
                'hz': round(self.rate.hz, 1),
                'count': len(self.tracker.tracks()),
            }
        st['still'] = self.still()
        st['ghosts'] = self.ghosts     # tracks not shown: too near/far, or nothing there for the LiDAR
        self.status_pub.publish(String(data=json.dumps(st)))

    def destroy_node(self):
        self.running = False
        with self.lock:
            if self.radar is not None:
                try:
                    self.radar.ser.close()
                except Exception:
                    pass
        super().destroy_node()


def main():
    rclpy.init()
    node = RadarNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
