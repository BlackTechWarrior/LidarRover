#!/usr/bin/env python3
"""The direction-aware safety check on its own: no ROS, no rover. Needs Python + numpy.

    python3 sim/test_guard.py          (or, on a computer without numpy:
    docker run --rm -v "$PWD":/repo:ro rover-sim python3 /repo/sim/test_guard.py)

For every case it prints the command asked, the command let through, the rule and the verdict,
next to what the fixed zones used until 11/12 did with the same command and the same LiDAR points.
"""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'ros2_ws', 'src', 'rover_bringup', 'scripts'))
import numpy as np  # noqa: E402
import rover_guard as G  # noqa: E402
import rover_escape as E  # noqa: E402


def wall(x0, y0, x1, y1, every=0.02):
    n = max(2, int(math.hypot(x1 - x0, y1 - y0) / every))
    return [(x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n) for i in range(n + 1)]


def old_zones(points, v, w):
    """collision_monitor's fixed stop strip and turn zones (rover_escape.py keeps the same numbers)."""
    return 'stop' if E.refused(E.zones(points), v, w) else 'pass'


def run(points, v, w, turn_gain, seconds=3.0):
    """Hold the stick for 3 s against fixed obstacles, with what makes the real rover hard to stop:
    the guard sees the world 0.2 s late, the motors follow with a lag, the rover goes 1.3 x the
    asked speed and turns at `turn_gain` x the asked rate.
    -> rules in order, first and last command sent, metres moved, degrees turned, closest approach."""
    world = G.as_points(points)
    g = G.Guard()
    pose, vel = (0.0, 0.0, 0.0), (0.0, 0.0)
    past = [pose] * 5
    rules, sent = [], []
    closest = 9.9
    dt = 0.05
    for i in range(int(seconds / dt)):
        seen = G.seen_from(world, past[0]) if len(world) else world
        vo, wo, rule, _ = g.filter(seen, v, w, now=i * dt)
        if not rules or rules[-1] != rule:
            rules.append(rule)
        sent.append((vo, wo))
        vel = (vel[0] + (vo * 1.3 - vel[0]) * dt / 0.2, vel[1] + (wo * turn_gain - vel[1]) * dt / 0.2)
        x, y, th = pose
        pose = (x + vel[0] * math.cos(th) * dt, y + vel[0] * math.sin(th) * dt, th + vel[1] * dt)
        past = past[1:] + [pose]
        if len(world):
            closest = min(closest, float(E_dist(G.seen_from(world, pose)).min()))
    return rules, sent[4], sent[-1], math.hypot(pose[0], pose[1]), math.degrees(pose[2]), closest


def E_dist(q):
    """Signed distance to the chassis outline: negative = inside it."""
    dx, dy = np.abs(q[:, 0]) - G.DEFAULTS['half_len'], np.abs(q[:, 1]) - G.DEFAULTS['half_wid']
    return np.where((dx <= 0) & (dy <= 0), np.maximum(dx, dy), np.hypot(np.maximum(dx, 0), np.maximum(dy, 0)))


FAILED = []


def case(title, points, rows):
    print(f'\n{title}')
    print(f'   {"push":27s} {"asked":>14s}  {"sent at once":>14s}  {"sent after 3 s":>14s}  {"rules":18s} {"old zones":9s} result')
    for label, v, w, want in rows:
        worst = None
        for gain in (1.0, 0.5):
            rules, first, last, moved, turned, closest = run(points, v, w, gain)
            went = moved > 0.10 or abs(turned) > 15
            good = {'pass': rules[0] == 'clear' and went, 'go': went, 'block': moved < 0.06 and abs(turned) < 8,
                    'no forward': moved < 0.10}[want] and closest > 0.005
            if worst is None or not good:
                worst = (good, rules, first, last, moved, turned, closest)
            if not good:
                break
        good, rules, first, last, moved, turned, closest = worst
        if not good:
            FAILED.append(f'{title}: {label}')
        near = f', closest {closest * 100:.0f} cm' if closest < 9 else ''
        print(f'   {label:27s} ({v:+.2f}, {w:+.2f})  ({first[0]:+.2f}, {first[1]:+.2f})  ({last[0]:+.2f}, {last[1]:+.2f})  '
              f'{">".join(rules):18s} {old_zones(points, v, w):9s} {"ok  " if good else "FAIL"} wanted "{want}": '
              f'moved {moved:.2f} m, turned {turned:+.0f} deg{near}')


ALL = [('forward', 0.8, 0.0), ('back', -0.8, 0.0), ('turn left', 0.0, 2.0), ('turn right', 0.0, -2.0),
       ('forward + left', 0.5, 1.2), ('forward + right', 0.5, -1.2), ('back + left', -0.5, -1.2), ('back + right', -0.5, 1.2)]

case('A. Open floor: all controller directions work', [], [(n, v, w, 'pass') for n, v, w in ALL])

ahead = wall(0.43, -1.5, 0.43, 1.5)
case('B. Facing a wall square on, 10 cm from the bumper', ahead, [
    ('forward', 0.8, 0.0, 'block'), ('gentle forward', 0.2, 0.0, 'block'),
    ('forward + left', 0.5, 1.2, 'block'), ('forward + right', 0.5, -1.2, 'block'),
    ('turn left', 0.0, 2.0, 'block'), ('back', -0.8, 0.0, 'pass'), ('back + left', -0.5, -1.2, 'pass')])

far = wall(0.93, -1.5, 0.93, 1.5)
case('B2. The same wall 60 cm away: approaching is slowed, not stopped', far, [
    ('forward', 0.8, 0.0, 'go'), ('gentle forward', 0.2, 0.0, 'pass'), ('turn left', 0.0, 2.0, 'pass')])

for gap in (0.25, 0.45):
    c = 0.33 + 0.292 + gap * math.sqrt(2)
    diag = [(c + y, y) for y in np.arange(-1.5, 1.0, 0.015)]
    case(f'C. Facing a wall at 45 degrees (ahead and to the right), front-right corner {gap * 100:.0f} cm from it', diag, [
        ('forward (at it)', 0.8, 0.0, 'go'),
        ('forward + left (away)', 0.5, 1.2, 'go'),
        ('forward + hard left', 0.25, 2.0, 'go'),
        ('turn left (away)', 0.0, 2.0, 'pass'),
        ('back', -0.8, 0.0, 'pass')])

c = 0.33 + 0.292 + 0.10 * math.sqrt(2)
diag = [(c + y, y) for y in np.arange(-1.5, 1.0, 0.015)]
case('C2. The same wall with the corner 10 cm from it: no forward, but it can still steer out', diag, [
    ('forward', 0.8, 0.0, 'no forward'), ('forward + right (held 3 s)', 0.5, -1.2, 'go'),      # turns right on the spot until it faces away, then drives: never closer than now
    ('forward + left (away)', 0.5, 1.2, 'go'), ('turn left (away)', 0.0, 2.0, 'go'), ('back', -0.8, 0.0, 'pass')])

side = wall(-1.5, 0.542, 1.5, 0.542)
case('D. Alongside a wall on the left, 25 cm from the wheels', side, [
    ('forward', 0.8, 0.0, 'pass'), ('back', -0.8, 0.0, 'pass'), ('turn right', 0.0, -2.0, 'pass'),
    ('turn left', 0.0, 2.0, 'pass'), ('forward + right (away)', 0.5, -1.2, 'pass'), ('forward + left (into it)', 0.5, 1.2, 'go')])

tight = wall(-1.5, 0.372, 1.5, 0.372)
case('D2. Alongside a wall 8 cm from the wheels: the corners would hit, so no turn on the spot', tight, [
    ('forward', 0.8, 0.0, 'pass'), ('back', -0.8, 0.0, 'pass'),
    ('turn left', 0.0, 2.0, 'block'), ('turn right', 0.0, -2.0, 'block'),
    ('forward + left (into it)', 0.5, 1.2, 'no forward')])

leg = [(0.50, 0.20), (0.51, 0.21), (0.50, 0.22), (0.52, 0.20)]
case('E. A chair leg ahead on the left, 17 cm past the bumper (what Nav2 meets on a corner)', leg, [
    ('forward', 0.4, 0.0, 'no forward'), ('forward + right (round it)', 0.3, -1.0, 'go'),
    ('turn right', 0.0, -1.3, 'go'), ('back', -0.25, 0.0, 'pass')])

box = wall(0.40, -1, 0.40, 1) + wall(-0.40, -1, -0.40, 1) + wall(-1, 0.34, 1, 0.34) + wall(-1, -0.34, 1, -0.34)
case('F. Boxed in on every side: a truly blocked rover stays put', box, [(n, v, w, 'block') for n, v, w in ALL])

# the safety net itself
g = G.Guard()
assert g.filter(ahead, 0.8, 0.0, 0.0)[2] == 'stop' and g.filter([], 0.8, 0.0, 0.1)[2] == 'stop', 'a stop must hold for 0.4 s'
assert g.filter([], 0.8, 0.0, 0.6)[2] in ('clear', 'slow'), 'and release after it'
assert g.filter(ahead, -0.8, 0.0, 0.05)[2] == 'clear', 'another direction is judged afresh'

print('\n' + (f'FAILED: {FAILED}' if FAILED else 'all cases ok'))
sys.exit(1 if FAILED else 0)
