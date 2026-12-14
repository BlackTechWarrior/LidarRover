#!/usr/bin/env python3
"""Drives the simulated rover through the situations that used to leave it stuck, and checks the
outcome. Run by sim/run_sim.sh test [names]. Each scenario prints ok / FAIL."""
import json
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from collections import Counter

from geometry_msgs.msg import PoseStamped, Twist
from sensor_msgs.msg import Joy
from nav_msgs.msg import OccupancyGrid, Odometry
from std_msgs.msg import Bool, String


class Driver(Node):
    def __init__(self):
        super().__init__('scenario')
        self.pose = None
        self.events = []
        self.auto = {}
        self.mode = None
        self.exploring = False
        self.map = None
        self.create_subscription(PoseStamped, '/rover/pose', self.on_pose, 5)
        # the pretend room lives in the odom frame (the map frame can sit a little off it), so
        # obstacles are placed from /odom
        self.true = (0.0, 0.0, 0.0)
        self.create_subscription(Odometry, '/odom', self.on_odom, 5)
        self.create_subscription(String, '/rover/nav_event', lambda m: self.events.append(json.loads(m.data)), 20)
        self.recoveries = 0
        self.create_subscription(String, '/rover/autonomy', self.on_auto, 5)
        self.create_subscription(String, '/rover/mode', lambda m: setattr(self, 'mode', m.data), 5)
        self.create_subscription(Bool, '/rover/explore_status', lambda m: setattr(self, 'exploring', m.data), 5)
        self.create_subscription(OccupancyGrid, '/map', lambda m: setattr(self, 'map', m),
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                            reliability=ReliabilityPolicy.RELIABLE))
        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 5)
        self.mode_pub = self.create_publisher(String, '/rover/set_mode', 5)
        self.world_pub = self.create_publisher(String, '/sim/world', 5)
        self.explore_pub = self.create_publisher(Bool, '/rover/toggle_explore', 5)
        # manual driving (the web GUI's stick) and what the safety chain does with it
        self.joy_pub = self.create_publisher(Joy, '/rover/joy_gui', 5)
        self.ask = self.safe = (0.0, 0.0)
        self.guard = {}
        self.safety = {}
        self.rules = []          # every safety verdict while a test listens: (time, rule)
        self.states = []         # supervisor states over time
        self.create_subscription(Twist, '/cmd_vel_mux', lambda m: setattr(self, 'ask', (m.linear.x, m.angular.z)), 10)
        self.create_subscription(Twist, '/cmd_vel_safe', lambda m: setattr(self, 'safe', (m.linear.x, m.angular.z)), 10)
        self.create_subscription(String, '/rover/guard', self.on_guard, 10)
        self.create_subscription(String, '/rover/safety', self.on_safety, 10)

    def on_pose(self, m):
        q = m.pose.orientation
        self.pose = (m.pose.position.x, m.pose.position.y,
                     math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def on_odom(self, m):
        q = m.pose.pose.orientation
        self.true = (m.pose.pose.position.x, m.pose.pose.position.y,
                     math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def on_auto(self, m):
        new = json.loads(m.data)
        if new.get('state') == 'escaping' and self.auto.get('state') != 'escaping':
            self.recoveries += 1
        self.auto = new

    def stops(self):
        """How many separate times the safety check refused a command since rules were cleared."""
        return sum(1 for i, (t, r) in enumerate(self.rules) if r.startswith('stop') and (i == 0 or not self.rules[i - 1][1].startswith('stop')))

    def on_guard(self, m):
        self.guard = json.loads(m.data)
        self.rules.append((time.time(), self.guard.get('rule', '')))

    def on_safety(self, m):
        self.safety = json.loads(m.data)
        if not self.guard:       # guard:=zones: collision_monitor's verdict, via the master node
            rule = 'stop' if self.safety.get('blocked') else 'slow' if self.safety.get('slowed') else 'clear'
            zone = self.safety.get('polygon') or ''
            self.rules.append((time.time(), rule + (f' ({zone})' if zone and rule != 'clear' else '')))

    def set_manual(self):
        self.mode_pub.publish(String(data='manual'))
        return self.wait(lambda: self.mode == 'manual', 5, 'manual mode')

    def drive(self, lin, ang, seconds, until=None):
        """Hold the stick (lin, ang in -1..1) for `seconds`. -> what was asked, what reached the
        motors, the safety rule that applied most of the time, how far the rover went and turned."""
        start = self.true
        t0 = time.time()
        asks, outs = [], []
        while time.time() - t0 < seconds:
            j = Joy()
            j.axes = [float(ang), float(lin), 0.0, 0.0]
            j.buttons = [0] * 12
            self.joy_pub.publish(j)
            rclpy.spin_once(self, timeout_sec=0.05)
            if time.time() - t0 > 0.4:
                asks.append(self.ask)
                outs.append(self.safe)
            if until is not None and until():
                break
        rules = Counter(r for t, r in self.rules if t >= t0 + 0.3)
        end_out = outs[-1] if outs else (0.0, 0.0)
        for _ in range(6):                       # let go
            j = Joy()
            j.axes = [0.0, 0.0, 0.0, 0.0]
            j.buttons = [0] * 12
            self.joy_pub.publish(j)
            rclpy.spin_once(self, timeout_sec=0.05)
        self.spin(0.4)
        mid = len(outs) // 2
        return {'ask': asks[mid] if asks else (0.0, 0.0), 'out': outs[mid] if outs else (0.0, 0.0), 'end_out': end_out,
                'rule': rules.most_common(1)[0][0] if rules else '-', 'rules': dict(rules),
                'moved': math.hypot(self.true[0] - start[0], self.true[1] - start[1]),
                'turned': math.degrees(math.atan2(math.sin(self.true[2] - start[2]), math.cos(self.true[2] - start[2])))}

    def spin(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.1)

    def wait(self, cond, timeout, what=''):
        end = time.time() + timeout
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
            if cond():
                return True
        print(f'   (timed out after {timeout:.0f} s waiting for {what}; pose {self.fmt()}, supervisor {self.auto})')
        return False

    def fmt(self):
        return 'unknown' if self.pose is None else '(%.2f, %.2f, %.0f deg)' % (self.pose[0], self.pose[1], math.degrees(self.pose[2]))

    def goal(self, x, y, yaw=0.0):
        self.events.clear()
        p = PoseStamped()
        p.header.frame_id = 'map'
        p.header.stamp = self.get_clock().now().to_msg()
        p.pose.position.x, p.pose.position.y = float(x), float(y)
        p.pose.orientation.z, p.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.goal_pub.publish(p)

    def world(self, **cmd):
        self.world_pub.publish(String(data=json.dumps(cmd)))

    def happened(self, name):
        return any(e['event'] == name for e in self.events)

    def near(self, x, y, tol=0.45):
        return self.pose is not None and math.hypot(self.pose[0] - x, self.pose[1] - y) < tol

    def set_auto(self):
        self.mode_pub.publish(String(data='auto'))
        return self.wait(lambda: self.mode == 'auto', 5, 'auto mode')


def result(name, ok, extra=''):
    print(('ok   ' if ok else 'FAIL ') + name, extra, flush=True)
    return ok


def s_ready(d):
    ok = d.wait(lambda: d.pose is not None and d.map is not None and 'state' in d.auto, 90, 'map, pose and supervisor')
    d.spin(12)   # Nav2 finishes activating
    return result('stack comes up', ok and d.set_auto())


def s_simple_goal(d):
    d.goal(1.5, -1.5)
    ok = d.wait(lambda: d.happened('reached') or d.happened('unreachable'), 60, 'goal result')
    return result('plain goal is reached', ok and d.happened('reached') and d.near(1.5, -1.5), d.fmt())


def s_blocker_appears(d):
    """Driving through the doorway, a box lands right in front of the rover, on the route, and stays.
    It has to stop, get itself clear and find the way round (the doorway is still passable)."""
    d.goal(4.5, 0.4)
    d.wait(lambda: d.pose[0] > 1.2, 40, 'rover under way')
    x, y, _ = d.true
    d.world(add={'name': 'box', 'box': [x + 0.75, y - 0.25, x + 1.0, y + 0.25]})
    ok = d.wait(lambda: d.happened('reached') or d.happened('unreachable'), 150, 'goal result')
    d.world(remove='box')
    return result('blocker dropped in front: gets round it', ok and d.happened('reached'), d.fmt())


def s_passing_person(d):
    """Something crosses the route for 3 s and goes away. The rover should wait/keep its route and
    arrive, not give up."""
    d.goal(0.0, 0.0)
    d.wait(lambda: d.pose[0] < 3.6, 40, 'rover under way')
    x, y, th = d.true
    bx, by = x + 0.9 * math.cos(th), y + 0.9 * math.sin(th)
    d.world(add={'name': 'person', 'box': [bx - 0.15, by - 0.15, bx + 0.15, by + 0.15]})
    d.spin(3.0)
    d.world(remove='person')
    ok = d.wait(lambda: d.happened('reached') or d.happened('unreachable'), 150, 'goal result')
    return result('something crosses the route for 3 s: still arrives', ok and d.happened('reached'), d.fmt())


def s_wedged(d):
    """Boxes appear on three sides while it drives (nose, left, right): the only way is back out."""
    d.goal(-0.5, 1.5)        # start from the open middle of the first room, goal on the known map,
    d.wait(lambda: d.happened('reached') or d.happened('unreachable'), 120, 'getting to the start spot')
    x0, y0, _ = d.pose       # so the test doesn't depend on what ran before it
    d.goal(1.2, -2.0)
    d.wait(lambda: math.hypot(d.pose[0] - x0, d.pose[1] - y0) > 0.8, 40, 'rover under way')
    x, y, th = d.true
    c, s = math.cos(th), math.sin(th)

    def at(fx, fy, r=0.12):
        px, py = x + c * fx - s * fy, y + s * fx + c * fy
        return [px - r, py - r, px + r, py + r]
    d.world(add={'name': 'w1', 'box': at(0.75, 0.0)})
    d.world(add={'name': 'w2', 'box': at(0.55, 0.55)})
    d.world(add={'name': 'w3', 'box': at(0.55, -0.55)})
    ok = d.wait(lambda: d.happened('reached') or d.happened('unreachable'), 180, 'goal result')
    for n in ('w1', 'w2', 'w3'):
        d.world(remove=n)
    return result('boxed on three sides: backs out and still arrives', ok and d.happened('reached'), d.fmt())


def s_nose(d):
    """A box lands 7 cm in front of the bumper, wider than the rover. Forward is refused and so
    are both turns on the spot (the front corners would sweep through it): it has to reverse out."""
    d.goal(-0.5, 1.5)        # start from the open middle of the first room every time
    d.wait(lambda: d.happened('reached') or d.happened('unreachable'), 120, 'getting to the start spot')
    x0, y0, _ = d.pose
    d.goal(1.2, -2.0)
    d.wait(lambda: math.hypot(d.pose[0] - x0, d.pose[1] - y0) > 0.8, 40, 'rover under way')
    x, y, th = d.true
    c, s = math.cos(th), math.sin(th)
    px, py = x + c * 0.85, y + s * 0.85     # a 0.9 m square block whose nearest face is ~7 cm past the bumper
    d.world(add={'name': 'nose', 'box': [px - 0.45, py - 0.45, px + 0.45, py + 0.45]})
    ok = d.wait(lambda: d.happened('reached') or d.happened('unreachable'), 180, 'goal result')
    d.world(remove='nose')
    return result('box right at the bumper: reverses out and still arrives', ok and d.happened('reached'), d.fmt())


def s_unreachable(d):
    """A goal outside the room: must be reported as unreachable, quickly, without wandering."""
    start = d.pose
    t0 = time.time()
    d.goal(9.0, 0.0)
    ok = d.wait(lambda: d.happened('unreachable') or d.happened('reached'), 90, 'goal result')
    took = time.time() - t0
    moved = math.hypot(d.pose[0] - start[0], d.pose[1] - start[1])
    return result('goal outside the room: says so', ok and d.happened('unreachable'),
                  f'after {took:.0f} s, moved {moved:.2f} m')


def s_explore(d):
    """Auto-map must cover both rooms, say it is done, and come back to where it started."""
    start = d.pose
    d.events.clear()
    d.explore_pub.publish(Bool(data=True))
    ok = d.wait(lambda: d.happened('explored'), 600, 'auto-map to finish')
    ev = next((e for e in d.events if e['event'] == 'explored'), {})
    known = sum(1 for v in d.map.data if v == 0) * d.map.info.resolution ** 2 if d.map else 0
    r1 = result('auto-map finishes by itself with the room closed', ok and ev.get('closed', False),
                f'{ev}, free floor mapped {known:.1f} m2 (the two rooms are ~48 m2)')
    r2 = result('auto-map mapped both rooms', known > 38.0)
    ok = d.wait(lambda: d.happened('home') or d.happened('home_failed'), 180, 'return to the start')
    r3 = result('returns to where auto-map was started', ok and d.happened('home') and d.near(start[0], start[1], 0.5), d.fmt())
    return r1 and r2 and r3


def row(label, r, verdict):
    print(f'   {label:34s} in ({r["ask"][0]:+.2f} m/s, {r["ask"][1]:+.2f} rad/s)  out ({r["out"][0]:+.2f}, {r["out"][1]:+.2f})'
          f'  rule {r["rule"]:22s} moved {r["moved"]:.2f} m, turned {r["turned"]:+4.0f} deg   {verdict}', flush=True)


def s_manual(d):
    """The stick against the safety check, in manual mode: open floor, a wall square ahead, boxed
    in, a wall at an angle, and alongside a wall. Prints input, output, rule and result per push."""
    if not d.set_manual():
        return result('manual driving', False, 'no manual mode')
    d.spin(1.0)
    ok = True

    def check(label, r, good, want):
        nonlocal ok
        ok = ok and good
        row(label, r, ('ok: ' if good else 'FAIL: ') + want)

    print('  A. open floor: every direction drives')
    for label, lin, ang in (('forward', 0.5, 0.0), ('back', -0.5, 0.0), ('turn left', 0.0, 1.0), ('turn right', 0.0, -1.0),
                            ('forward + left', 0.5, 0.5), ('back + right', -0.5, 0.5), ('forward + right', 0.5, -0.5), ('back + left', -0.5, -0.5)):
        r = d.drive(lin, ang, 1.2)
        check(label, r, (r['moved'] > 0.1 or abs(r['turned']) > 15) and r['rule'] in ('clear', '-'), 'passes untouched')

    def face(th, tol=0.04):
        # line the rover up (the pretend room's walls are along x and y)
        def err():
            return math.atan2(math.sin(th - d.true[2]), math.cos(th - d.true[2]))
        for _ in range(40):
            if abs(err()) < tol:
                break
            d.drive(0.0, 0.5 if err() > 0 else -0.5, 0.25 if abs(err()) > 0.3 else 0.12)
        return abs(err()) < 0.12

    print('  B. a wall square ahead, 10 cm from the bumper')
    face(0.0)
    x, y, _ = d.true
    d.world(add={'name': 'wall', 'box': [x + 0.43, y - 1.5, x + 0.60, y + 1.5]})
    d.spin(1.0)
    r = d.drive(1.0, 0.0, 1.5)
    check('full forward (into the wall)', r, r['moved'] < 0.05 and abs(r['out'][0]) < 0.02, 'blocked')
    r = d.drive(0.3, 0.0, 1.5)
    check('gentle forward (into the wall)', r, r['moved'] < 0.08, 'blocked')
    r = d.drive(-0.5, 0.0, 1.0)
    check('back (away)', r, r['moved'] > 0.2, 'allowed')
    d.world(remove='wall')
    d.spin(0.5)

    print('  F. boxed in: 8 cm front and back, 5 cm each side')
    face(0.0)
    x, y, _ = d.true
    d.world(add={'name': 'f1', 'box': [x + 0.41, y - 0.7, x + 0.55, y + 0.7]})
    d.world(add={'name': 'f2', 'box': [x - 0.55, y - 0.7, x - 0.41, y + 0.7]})
    d.world(add={'name': 'f3', 'box': [x - 0.7, y + 0.342, x + 0.7, y + 0.45]})
    d.world(add={'name': 'f4', 'box': [x - 0.7, y - 0.45, x + 0.7, y - 0.342]})
    d.spin(1.0)
    for label, lin, ang in (('forward', 1.0, 0.0), ('back', -1.0, 0.0), ('turn left', 0.0, 1.0), ('turn right', 0.0, -1.0),
                            ('forward + left', 0.6, 0.6), ('back + right', -0.6, 0.6)):
        r = d.drive(lin, ang, 1.2)
        check(label, r, r['moved'] < 0.05 and abs(r['turned']) < 6, 'blocked')
    for n in ('f1', 'f2', 'f3', 'f4'):
        d.world(remove=n)
    d.spin(0.5)

    print('  C. facing a wall at 45 degrees, its nearest corner 30 cm from the wall')
    face(-math.pi / 4)
    x, y, th = d.true
    corner = x + 0.33 * math.cos(th) - 0.292 * math.sin(th)      # front-left corner, the one nearest the wall
    face_x = corner + 0.30
    d.world(add={'name': 'wall', 'box': [face_x, y - 3.0, face_x + 0.2, y + 3.0]})
    d.spin(1.0)

    def gap():
        x, y, th = d.true
        return face_x - max(x + sx * 0.33 * math.cos(th) - sy * 0.292 * math.sin(th) for sx in (1, -1) for sy in (1, -1))
    r = d.drive(1.0, 0.0, 2.0)
    check('full forward (towards the wall)', r, gap() > 0.02 and abs(r['end_out'][0]) < 0.02, f'slowed, then blocked {gap() * 100:.0f} cm short')
    r = d.drive(0.6, 0.6, 1.2)
    check('forward + left (into the wall)', r, gap() > 0.02 and r['moved'] < 0.08, 'forward part refused')
    g0, p0 = gap(), d.true
    r = d.drive(0.6, -0.6, 4.0, until=lambda: math.hypot(d.true[0] - p0[0], d.true[1] - p0[1]) > 0.35)
    check('forward + right (steers away)', r, gap() > 0.02 and r['moved'] > 0.3,
          f'allowed without reversing: {r["rules"]}, gap {g0 * 100:.0f} -> {gap() * 100:.0f} cm')

    print('  D. alongside the wall (wall on the left)')
    face(-math.pi / 2)
    g0 = gap()
    r = d.drive(-0.5, 0.0, 1.0)
    check(f'back ({g0 * 100:.0f} cm from the wall)', r, r['moved'] > 0.2 and gap() > 0.02, 'allowed')
    r = d.drive(0.5, 0.0, 1.0)
    check('forward', r, r['moved'] > 0.2 and gap() > 0.02, 'allowed')
    r = d.drive(0.5, -0.5, 1.0)
    check('forward + right (away from the wall)', r, gap() > 0.02 and (r['moved'] > 0.15 or abs(r['turned']) > 15), f'allowed, gap now {gap() * 100:.0f} cm')
    r = d.drive(0.0, 1.0, 1.5)
    check('turn left (nose at the wall)', r, gap() > 0.02, f'never touches: gap {gap() * 100:.0f} cm')
    r = d.drive(1.0, 0.0, 2.0)
    check('then full forward at it', r, gap() > 0.02, f'never touches: gap {gap() * 100:.0f} cm')
    d.world(remove='wall')
    d.spin(0.5)
    d.set_auto()
    return result('manual: safe pushes drive, unsafe ones are blocked', ok)


def s_corner(d):
    """Auto, the tight spot: through the doorway and straight round the end of the dividing wall,
    with a box narrowing the doorway. Counts how often it had to stop and recover on the way."""
    d.goal(-0.5, 0.4)
    d.wait(lambda: d.happened('reached') or d.happened('unreachable'), 120, 'getting to the start spot')
    d.world(add={'name': 'crate', 'box': [2.2, 0.75, 2.8, 1.0]})     # doorway 1.2 m -> 0.95 m
    d.spin(1.0)
    escapes, last = 0, None
    t0 = time.time()
    d.rules.clear()
    d.goal(3.4, -1.3)
    end = time.time() + 150
    while time.time() < end and not (d.happened('reached') or d.happened('unreachable')):
        rclpy.spin_once(d, timeout_sec=0.1)
        st = d.auto.get('state')
        if st == 'escaping' and last != 'escaping':
            escapes += 1
        last = st
    took = time.time() - t0
    stops = sum(1 for i, (t, r) in enumerate(d.rules) if r.startswith('stop') and (i == 0 or not d.rules[i - 1][1].startswith('stop')))
    steers = sum(1 for i, (t, r) in enumerate(d.rules) if r == 'steer' and (i == 0 or d.rules[i - 1][1] != 'steer'))
    d.world(remove='crate')
    return result('auto round a tight corner: arrives', d.happened('reached'),
                  f'in {took:.0f} s, {escapes} recoveries, {stops} stops, {steers} steer-outs, at {d.fmt()}')


def s_deadend(d):
    """A lane 0.95 m wide between the room's wall and a row of furniture, shut at the far end
    (the lab's whiteboard wall and chairs on 11/12). The rover drives in, then is sent elsewhere:
    it can't turn round in there, so it has to back out the way it came."""
    d.goal(-1.2, 0.0)
    d.wait(lambda: d.happened('reached') or d.happened('unreachable'), 120, 'getting to the start spot')
    d.world(add={'name': 'row', 'box': [-0.4, -2.05, 2.5, -1.95]})      # lane: y -3.0 .. -2.05, open at x = -0.4
    d.spin(6.0)
    d.goal(1.6, -2.52)
    ok_in = d.wait(lambda: d.happened('reached') or d.happened('unreachable'), 120, 'driving into the lane')
    inside = d.happened('reached') and d.true[0] > 1.0 and d.true[1] < -2.1
    d.recoveries = 0
    t0 = time.time()
    d.goal(-1.2, 0.5)
    ok = d.wait(lambda: d.happened('reached') or d.happened('unreachable'), 150, 'getting back out')
    took = time.time() - t0
    d.world(remove='row')
    return result('dead-end lane: backs out the way it came and carries on', ok_in and inside and ok and d.happened('reached'),
                  f'(in the lane: {inside}; out and at the goal in {took:.0f} s, {d.recoveries} recoveries) {d.fmt()}')


SCENARIOS = {'manual': s_manual, 'corner': s_corner, 'deadend': s_deadend,
             'simple': s_simple_goal, 'blocker': s_blocker_appears, 'person': s_passing_person,
             'wedged': s_wedged, 'nose': s_nose, 'unreachable': s_unreachable, 'explore': s_explore}


def main():
    rclpy.init()
    d = Driver()
    names = sys.argv[1:] or list(SCENARIOS)
    results = [s_ready(d)]
    if results[0]:
        for n in names:
            print(f'-- {n}', flush=True)
            t0, d.recoveries = time.time(), 0
            d.rules.clear()
            results.append(SCENARIOS[n](d))
            print(f'     [{n}: {time.time() - t0:.0f} s, {d.recoveries} recoveries, {d.stops()} safety stops]', flush=True)
            d.spin(2.0)
    print(f'\n{sum(results)}/{len(results)} passed')
    sys.exit(0 if all(results) else 1)


if __name__ == '__main__':
    main()
