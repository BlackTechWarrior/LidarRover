#!/usr/bin/env python3
"""A pretend LiDAR for testing the whole stack without the rover (see sim/README.md).

The rover itself is rover_master_node with dry_run:=true dry_run_moves:=true: it "moves" exactly as
commanded and publishes /odom. This node knows a room (walls as line segments, in the odom frame,
which starts at the rover's starting spot) and publishes the /scan a LiDAR on the rover would see.

Obstacles can be dropped in and taken out while it runs:
    ros2 topic pub -1 /sim/world std_msgs/String '{data: "{\"add\": {\"name\": \"box\", \"box\": [1.0, -0.2, 1.3, 0.2]}}"}'
    ros2 topic pub -1 /sim/world std_msgs/String '{data: "{\"remove\": \"box\"}"}'
"""
import json
import math
import random

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

BEAMS = 360
MAX_RANGE = 12.0


def box(x0, y0, x1, y1):
    return [(x0, y0, x1, y0), (x1, y0, x1, y1), (x1, y1, x0, y1), (x0, y1, x0, y0)]


# name -> list of segments (x0, y0, x1, y1). The rover starts at (0, 0) facing +x.
WORLDS = {
    # one 8 x 6 m room with a dividing wall that has a 1.2 m doorway, and a pillar
    'two_rooms': {
        'outer': box(-2.0, -3.0, 6.0, 3.0),
        'divider_a': [(2.5, -3.0, 2.5, -0.2)],
        'divider_b': [(2.5, 1.0, 2.5, 3.0)],
        'pillar': box(0.8, 1.4, 1.1, 1.7),
    },
    # an L-shaped room with a table (4 legs the rover can't pass between)
    'l_room': {
        'outer': [(-1.5, -2.0, 5.0, -2.0), (5.0, -2.0, 5.0, 1.5), (5.0, 1.5, 2.0, 1.5), (2.0, 1.5, 2.0, 5.0),
                  (2.0, 5.0, -1.5, 5.0), (-1.5, 5.0, -1.5, -2.0)],
        'leg1': box(3.0, -0.6, 3.06, -0.54), 'leg2': box(3.5, -0.6, 3.56, -0.54),
        'leg3': box(3.0, -1.1, 3.06, -1.04), 'leg4': box(3.5, -1.1, 3.56, -1.04),
    },
}


class FakeLidar(Node):
    def __init__(self):
        super().__init__('fake_lidar')
        self.declare_parameter('world', 'two_rooms')
        self.declare_parameter('noise', 0.01)      # metres, 1 sigma
        self.declare_parameter('max_range', MAX_RANGE)  # shorter = it has to drive to see the room
        self.declare_parameter('self_hit', '')     # "angle_deg,range_m": a part of the rover in the LiDAR's view
        self.world = {k: list(v) for k, v in WORLDS[self.get_parameter('world').value].items()}
        self.pose = (0.0, 0.0, 0.0)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(String, '/sim/world', self.on_world, 10)
        self.pub = self.create_publisher(LaserScan, '/scan', 10)
        self.create_timer(0.1, self.publish)

    def on_odom(self, msg):
        q = msg.pose.pose.orientation
        self.pose = (msg.pose.pose.position.x, msg.pose.pose.position.y,
                     math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def on_world(self, msg):
        try:
            cmd = json.loads(msg.data)
        except ValueError:
            return
        if 'add' in cmd:
            self.world[cmd['add']['name']] = box(*cmd['add']['box'])
        if 'remove' in cmd:
            self.world.pop(cmd['remove'], None)

    def publish(self):
        x, y, th = self.pose
        segs = [s for part in self.world.values() for s in part]
        noise = float(self.get_parameter('noise').value)
        reach = float(self.get_parameter('max_range').value)
        ranges = []
        for i in range(BEAMS):
            a = th - math.pi + i * (2 * math.pi / BEAMS)
            dx, dy = math.cos(a), math.sin(a)
            best = MAX_RANGE
            for x0, y0, x1, y1 in segs:
                ex, ey = x1 - x0, y1 - y0
                den = dx * ey - dy * ex
                if abs(den) < 1e-9:
                    continue
                t = ((x0 - x) * ey - (y0 - y) * ex) / den
                u = ((x0 - x) * dy - (y0 - y) * dx) / den
                if 0.0 < t < best and 0.0 <= u <= 1.0:
                    best = t
            ranges.append(float('inf') if best >= reach else max(0.05, best + random.gauss(0.0, noise)))
        hit = str(self.get_parameter('self_hit').value)
        if hit:
            deg, r = (float(v) for v in hit.split(','))
            k = int(round((math.radians(deg) + math.pi) / (2 * math.pi / BEAMS))) % BEAMS
            for j in (-1, 0, 1, 2):
                ranges[(k + j) % BEAMS] = r
        scan = LaserScan()
        scan.header.stamp = self.get_clock().now().to_msg()
        scan.header.frame_id = 'laser'
        scan.angle_min = -math.pi
        scan.angle_max = math.pi - 2 * math.pi / BEAMS
        scan.angle_increment = 2 * math.pi / BEAMS
        scan.scan_time = 0.1
        scan.range_min = 0.05
        scan.range_max = MAX_RANGE
        scan.ranges = ranges
        self.pub.publish(scan)


def main():
    rclpy.init()
    node = FakeLidar()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
