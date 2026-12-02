#!/usr/bin/env python3
"""Checks for scripts/rover_escape.py. Needs nothing but Python:  python3 sim/test_escape.py"""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                '..', 'ros2_ws', 'src', 'rover_bringup', 'scripts'))
import rover_escape as E  # noqa: E402


def wall(x0, y0, x1, y1, step=0.02):
    n = max(2, int(math.hypot(x1 - x0, y1 - y0) / step))
    return [(x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n) for i in range(n + 1)]


def drive(points, target, steps=40, dt=0.2):
    """Follow choose() for a while; -> (moves used, final pose in the start frame, freed?)."""
    pose = (0.0, 0.0, 0.0)
    used, prev = [], None
    for _ in range(steps):
        local = [E.to_frame(x, y, pose) for x, y in points]
        tgt = E.to_frame(target[0], target[1], pose) if target else None
        if E.is_free(local, tgt):
            return used, pose, True
        name, info = E.choose(local, tgt, previous=prev)
        if name is None:
            return used, pose, False
        v, w = E.MOVES[name]
        dx, dy, dth = E.pose_after(v, w, dt)
        c, s = math.cos(pose[2]), math.sin(pose[2])
        pose = (pose[0] + c * dx - s * dy, pose[1] + s * dx + c * dy, pose[2] + dth)
        # the imagined chassis must never end up in a wall
        assert min(E.edge_distance(*E.to_frame(x, y, pose)) for x, y in points) > 0.0, (name, pose)
        if not used or used[-1] != name:
            used.append(name)
        prev = name
    return used, pose, False


def check(name, cond, extra=''):
    print(('ok   ' if cond else 'FAIL ') + name, extra)
    return cond


results = []

# 1. nose against a wall, goal to the right-behind: must reverse (not push), then turn right
pts = wall(0.40, -1.5, 0.40, 1.5)
z = E.zones(pts)
results.append(check('wall ahead blocks forward only', z['fwd'] and not z['back'], z))
used, pose, freed = drive(pts, target=(-0.5, -1.5))
results.append(check('wall ahead: first move is a reverse', used and used[0].startswith('back'), used))
results.append(check('wall ahead: gets free', freed, (used, [round(v, 2) for v in pose])))

# 2. obstacle at the front-LEFT corner: the first turn must swing the nose RIGHT (away), and vice versa
box_left = wall(0.36, 0.05, 0.36, 0.45) + wall(0.36, 0.45, 0.10, 0.45)
used, pose, freed = drive(box_left, target=(0.3, -1.5))
results.append(check('obstacle front-left: never turns the nose left into it', pose[2] <= 0.01 and freed and not any('left' in u for u in used), (used, round(pose[2], 2))))
box_right = [(x, -y) for x, y in box_left]
used, pose, freed = drive(box_right, target=(0.3, 1.5))
results.append(check('obstacle front-right: never turns the nose right into it', pose[2] >= -0.01 and freed and not any('right' in u for u in used), (used, round(pose[2], 2))))

# 3. alongside a wall on the left (8 cm away), route goes left-behind: pivots are refused both ways,
#    so it has to arc away from the wall first
side = wall(-2.0, 0.37, 2.0, 0.37)
z = E.zones(side)
results.append(check('wall alongside blocks both pivots', z['pivot_left'] and z['pivot_right'], z))
used, pose, freed = drive(side, target=(-1.5, -1.0))
results.append(check('wall alongside: arcs away and gets free', freed and pose[1] < -0.03, (used, [round(v, 2) for v in pose])))

# 4. dead-end pocket (walls ahead, left and right): the only way is straight back out
pocket = wall(0.40, -0.40, 0.40, 0.40) + wall(-0.6, 0.40, 0.40, 0.40) + wall(-0.6, -0.40, 0.40, -0.40)
used, pose, freed = drive(pocket, target=(-2.0, 0.0), steps=60)
results.append(check('pocket: backs out', used and used[0] == 'back' and pose[0] < -0.3, (used, [round(v, 2) for v in pose])))

# 5. boxed in on all four sides: says so instead of pushing
cage = (wall(0.37, -0.35, 0.37, 0.35) + wall(-0.37, -0.35, -0.37, 0.35)
        + wall(-0.37, 0.33, 0.37, 0.33) + wall(-0.37, -0.33, 0.37, -0.33))
name, info = E.choose(cage, (2.0, 0.0))
results.append(check('boxed in: no move offered', name is None, info))

# 6. nothing near: already free, nothing to do
results.append(check('open floor is free', E.is_free([(3.0, 0.0), (3.0, 0.1), (3.0, 0.2)], (1.0, 0.0))))

# 7. learning nudges the choice but can't pick a refused move
name0, info0 = E.choose(pts, (-0.5, -1.5))
name1, _ = E.choose(pts, (-0.5, -1.5), learned={name0: 0.0})
results.append(check('learning can demote a move that never works', name1 != name0 or len(info0['options']) == 1, (name0, name1)))
name2, _ = E.choose(pts, (-0.5, -1.5), learned={'fwd': 1.0})
results.append(check('learning cannot pick a refused move', name2 != 'fwd', name2))

# 8. scan vs map agreement
W = H = 100
grid = [0] * (W * H)
for i in range(W):
    grid[50 * W + i] = 100          # a wall along y = 0 (row 50), map origin (-2.5, -2.5), 5 cm cells
scan = [(1.0, y / 50.0) for y in range(-25, 26)]   # rover sees a wall 1 m ahead
good, n = E.scan_map_agreement(scan, (0.0, -1.0, math.pi / 2), grid, W, H, 0.05, (-2.5, -2.5))
bad, _ = E.scan_map_agreement(scan, (0.0, -1.6, math.pi / 2), grid, W, H, 0.05, (-2.5, -2.5))
results.append(check('scan/map agreement: right pose high, wrong pose low', good > 0.8 and bad < 0.2, (round(good, 2), round(bad, 2), n)))

print(f'\n{sum(results)}/{len(results)} passed')
sys.exit(0 if all(results) else 1)
