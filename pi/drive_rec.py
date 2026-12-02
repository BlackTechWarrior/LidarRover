#!/usr/bin/env python3
"""Passive recorder: 20 Hz rows of asked / allowed / sent command, wheel speed, nearest thing ahead
and behind, and what collision_monitor is doing. Listens only. -> ~/rover_trial/drive_rec.csv"""
import math, os, time, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from nav2_msgs.msg import CollisionMonitorState
rclpy.init(); n = Node('drive_rec')
v = dict(mux=(0, 0), safe=(0, 0), act=(0, 0), odom=(0, 0), front=9.9, back=9.9, cm='0:', scan_t=0.0)
def tw(k): return lambda m: v.__setitem__(k, (m.linear.x, m.angular.z))
n.create_subscription(Twist, '/cmd_vel_mux', tw('mux'), 10)
n.create_subscription(Twist, '/cmd_vel_safe', tw('safe'), 10)
n.create_subscription(Twist, '/rover/active_cmd_vel', tw('act'), 10)
n.create_subscription(Odometry, '/odom', lambda m: v.__setitem__('odom', (m.twist.twist.linear.x, m.twist.twist.angular.z)), 10)
n.create_subscription(CollisionMonitorState, '/collision_monitor_state', lambda m: v.__setitem__('cm', f'{m.action_type}:{m.polygon_name}'), 10)
def scan(m):
    f = b = 9.9
    for i, r in enumerate(m.ranges):
        if not (0.16 < r < 9.0): continue
        a = m.angle_min + i * m.angle_increment
        x, y = r * math.cos(a), r * math.sin(a)
        if abs(y) < 0.33:
            if x > 0: f = min(f, x)
            else: b = min(b, -x)
    v['front'], v['back'], v['scan_t'] = f, b, time.time()
n.create_subscription(LaserScan, '/scan', scan, qos_profile_sensor_data)
out = open(os.path.expanduser('~/rover_trial/drive_rec.csv'), 'a', buffering=1)
out.write('t,ask_v,ask_w,ok_v,ok_w,sent_v,sent_w,wheel_v,wheel_w,front_m,back_m,scan_age,cm\n')
idle = 0
def tick():
    global idle
    busy = any(abs(x) > 0.01 for k in ('mux', 'safe', 'act', 'odom') for x in v[k])
    idle = 0 if busy else idle + 1
    if idle > 40: return            # nothing happening for 2 s: don't fill the card
    t = time.time()
    out.write('%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.3f,%.3f,%.2f,%.2f,%.2f,%s\n' % (
        t, *v['mux'], *v['safe'], *v['act'], *v['odom'], v['front'], v['back'], t - v['scan_t'], v['cm']))
n.create_timer(0.05, tick)
rclpy.spin(n)
