#!/usr/bin/env python3
"""Takes the rover's own parts out of the LiDAR scan:  /scan_raw -> /scan.
Optional (full_rover.launch.py scan_filter:=true, the default in the trial).

Why
    The LiDAR sees a flat slice all round. Anything of the rover's that sticks into that slice (the
    radar bracket, a cable loop, the camera mast) shows up as an obstacle that travels with the
    rover. collision_monitor can't tell: a few such points inside the chassis outline and it scales
    EVERY command to zero (its approach check sees "already in collision"), a few just ahead of
    the bumper and it refuses to go forward, for ever. That is the rover that "isn't stuck but
    won't move". It appeared when the radar went onto the chassis (11/11).

Two rules
    1. Inside the chassis outline (a box, slightly smaller than the chassis): always dropped.
       Nothing out in the room can be inside the rover.
    2. Learned: a beam that returns the SAME short range (within 3 cm, under 0.6 m) all the while
       the rover drives 0.3 m in a straight line AND turns 35 degrees (or turns 115 degrees on
       the spot) is part of the rover. Each test alone can be fooled, the pair can't:
         - straight driving: a wall alongside keeps its distance (but not when the rover turns);
         - a curve: whatever sits at the centre of the curve keeps its bearing and distance, e.g.
           a box corner the rover swings round (but not when it drives straight). The simulator
           caught exactly that, which is why distance covered in a curve doesn't count. Such beams are remembered in
       <experience_dir>/lidar_self_mask.json and dropped from then on, this run and the next, as
       long as the return stays at that range (a real obstacle closer or farther still shows).
       Delete the file after moving things on the chassis.

A dropped beam becomes "no return" (inf), which SLAM, the costmaps and collision_monitor all ignore.
If this node stops, /scan stops, and collision_monitor stops the rover (source_timeout): fail-safe.
"""
import array
import json
import math
import os
import subprocess
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


class ScanFilter(Node):
    def __init__(self):
        super().__init__('scan_filter_node')
        self.declare_parameter('box', [-0.315, 0.315, -0.277, 0.277])   # x min, x max, y min, y max (base_link)
        self.declare_parameter('lidar_x', 0.0)             # LiDAR ahead (+) of base_link, m
        self.declare_parameter('learn', True)
        self.declare_parameter('learn_reach', 0.6)         # m: only returns this close can be "the rover"
        self.declare_parameter('learn_travel', 0.3)        # m driven STRAIGHT ...
        self.declare_parameter('learn_turn', 0.6)          # ... and rad turned, with the range unchanged
        self.declare_parameter('learn_turn_only', 2.0)     # or this much turning ON THE SPOT alone
        self.declare_parameter('restart_driver', True)     # LiDAR silent: stop its driver, launch starts it again
        self.declare_parameter('silent_sec', 6.0)
        self.declare_parameter('experience_dir', os.path.expanduser('~/.rover/experience'))

        self.mask_file = os.path.join(os.path.expanduser(str(self.get_parameter('experience_dir').value)),
                                      'lidar_self_mask.json')
        self.learned = {}       # beam angle in whole degrees -> range (m)
        try:
            with open(self.mask_file) as f:
                self.learned = {int(k): float(v) for k, v in json.load(f).get('beams', {}).items()}
        except (OSError, ValueError):
            pass
        self.cos = self.sin = self.deg = None
        self.learn_mask = None  # per beam: range at or under which it is dropped (0 = never)
        self.ref = None         # per beam: the range being watched
        self.travel = None      # per beam: metres / radians moved while the range stayed put
        self.turn = None
        self.last_odom = None
        self.step = (0.0, 0.0)
        self.dropped_box = self.dropped_learned = 0

        self.pub = self.create_publisher(LaserScan, '/scan', 10)
        self.status_pub = self.create_publisher(String, '/rover/scan_filter', 5)
        self.create_subscription(LaserScan, '/scan_raw', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.on_odom, 5)
        self.create_timer(2.0, self.publish_status)
        self.started = self.last_scan = time.monotonic()
        self.seen_scan = False
        self.last_restart = 0.0
        self.restarts = 0
        self.create_timer(1.0, self.watchdog)
        self.get_logger().info(f'Dropping LiDAR returns inside the chassis box'
                               + (f' and {len(self.learned)} learned beam(s)' if self.learned else ''))

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        if self.last_odom is not None:
            d = math.hypot(p.x - self.last_odom[0], p.y - self.last_odom[1])
            a = abs(math.atan2(math.sin(yaw - self.last_odom[2]), math.cos(yaw - self.last_odom[2])))
            if d < 0.5 and a < 1.0:     # not a jump
                self.step = (self.step[0] + d, self.step[1] + a)
        self.last_odom = (p.x, p.y, yaw)

    def setup(self, msg, n):
        angles = msg.angle_min + np.arange(n) * msg.angle_increment
        self.cos, self.sin = np.cos(angles), np.sin(angles)
        self.deg = np.round(np.degrees(np.arctan2(self.sin, self.cos))).astype(int)
        self.ref = np.zeros(n)
        self.travel = np.zeros(n)
        self.turn = np.zeros(n)
        self.pivot = np.zeros(n)
        self.rebuild_mask()

    def rebuild_mask(self):
        self.learn_mask = np.array([self.learned.get(int(d), 0.0) for d in self.deg])
        self.learn_mask[self.learn_mask > 0] += 0.05

    def watchdog(self):
        """The RPLidar driver can go quiet without exiting (seen 11/12: it started, then published
        nothing, and the rover just stood there "blocked"). No scan for silent_sec: stop the driver;
        the launch file starts it again (respawn), which also restarts the LiDAR's motor."""
        now = time.monotonic()
        quiet = now - self.last_scan
        limit = float(self.get_parameter('silent_sec').value)
        if quiet < (limit if self.seen_scan else 20.0) or now - self.last_restart < 25.0:
            return
        self.last_restart = now
        if not self.get_parameter('restart_driver').value:
            self.get_logger().error(f'no LiDAR scan for {quiet:.0f} s', throttle_duration_sec=10.0)
            return
        self.restarts += 1
        self.get_logger().error(f'no LiDAR scan for {quiet:.0f} s: restarting the LiDAR driver ({self.restarts})')
        try:
            subprocess.run(['pkill', '-INT', '-f', 'rplidar_composition'], timeout=3)
        except (OSError, subprocess.SubprocessError) as e:
            self.get_logger().warn(f'could not stop the LiDAR driver: {e}')

    def on_scan(self, msg):
        self.last_scan = time.monotonic()
        self.seen_scan = True
        r = np.frombuffer(msg.ranges, dtype=np.float32).astype(np.float64)
        n = len(r)
        if self.cos is None or len(self.cos) != n:
            self.setup(msg, n)
        valid = np.isfinite(r) & (r > 0.0)     # incl. returns under range_min: those are the rover too
        x = float(self.get_parameter('lidar_x').value) + r * self.cos
        y = r * self.sin
        x0, x1, y0, y1 = self.get_parameter('box').value
        in_box = valid & (x > x0) & (x < x1) & (y > y0) & (y < y1)
        own = valid & ~in_box & (r <= self.learn_mask)
        if self.get_parameter('learn').value:
            self.learn(r, valid & ~in_box & ~own)
        drop = in_box | own
        if drop.any():
            self.dropped_box, self.dropped_learned = int(in_box.sum()), int(own.sum())
            out = r.astype(np.float32)
            out[drop] = np.inf
            ranges = array.array('f')
            ranges.frombytes(out.tobytes())
            msg.ranges = ranges
        else:
            self.dropped_box = self.dropped_learned = 0
        self.pub.publish(msg)

    def learn(self, r, candidates):
        d, a = self.step
        self.step = (0.0, 0.0)
        close = candidates & (r < float(self.get_parameter('learn_reach').value))
        same = close & (np.abs(r - self.ref) < 0.03) & (self.ref > 0)
        straight = d if (d > 0.002 and a < 0.3 * d) else 0.0      # under ~0.075 rad/s at 0.25 m/s
        on_the_spot = a if (a > 0.005 and d < 0.1 * a) else 0.0   # the centre moves < 10 cm per radian
        self.travel = np.where(same, self.travel + straight, 0.0)
        self.turn = np.where(same, self.turn + a, 0.0)
        self.pivot = np.where(same, self.pivot + on_the_spot, 0.0)
        self.ref = np.where(same, self.ref, np.where(close, r, 0.0))
        found = same & (((self.travel >= float(self.get_parameter('learn_travel').value))
                         & (self.turn >= float(self.get_parameter('learn_turn').value)))
                        | (self.pivot >= float(self.get_parameter('learn_turn_only').value)))
        if found.any():
            for i in np.nonzero(found)[0]:
                self.learned[int(self.deg[i])] = round(float(self.ref[i]), 3)
            self.travel[found] = 0.0
            self.turn[found] = 0.0
            self.pivot[found] = 0.0
            self.rebuild_mask()
            self.get_logger().warn(
                'Part of the rover is in the LiDAR\'s view at '
                + ', '.join(f'{int(self.deg[i])} deg / {self.ref[i]:.2f} m' for i in np.nonzero(found)[0])
                + ': ignoring it from now on (remembered in lidar_self_mask.json)')
            try:
                os.makedirs(os.path.dirname(self.mask_file), exist_ok=True)
                tmp = self.mask_file + '.tmp'
                with open(tmp, 'w') as f:
                    json.dump({'beams': self.learned}, f, indent=1)
                os.replace(tmp, self.mask_file)
            except OSError as e:
                self.get_logger().warn(f'could not save {self.mask_file}: {e}')

    def publish_status(self):
        self.status_pub.publish(String(data=json.dumps({
            'in_box': self.dropped_box, 'learned_hits': self.dropped_learned,
            'learned_beams': len(self.learned),
            'scan_age': round(time.monotonic() - self.last_scan, 1) if self.seen_scan else None,
            'driver_restarts': self.restarts})))


def main():
    rclpy.init()
    node = ScanFilter()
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
