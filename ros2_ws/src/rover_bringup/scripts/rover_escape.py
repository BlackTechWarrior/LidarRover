#!/usr/bin/env python3
"""Getting un-stuck: the geometry and the choice of move. No ROS in here, so it can be tested on
any computer (sim/test_escape.py).

The idea in one paragraph
    The rover is a 0.66 x 0.584 m rectangle that can drive forward, reverse, turn on the spot, or
    do any mix (an arc). collision_monitor (nav2_params.yaml) refuses some of those depending on
    where the LiDAR points are: a strip ahead blocks forward, a strip behind blocks reverse, and
    four corner-sweep zones block turning on the spot. When the rover is held up, there is nearly
    always SOME move that is still allowed. `choose()` tries a fixed menu of moves, plays each one
    forward ~1.5 s against the LiDAR points (does the rectangle hit anything?), and scores where
    each would leave the rover: more room around it, nose pointing towards where it wants to go,
    a clear lane in that direction. The best allowed move wins. It is asked again 5 times a second,
    so a reverse-arc turns into a pivot and then a forward roll as space opens up.

Frames: everything is in base_link at the moment of the scan: x forward, y left, metres, radians.
"""
import math

HALF_LEN = 0.33     # base_link to the front / rear edge
HALF_WID = 0.292    # base_link to the outside of the wheels

# ---- collision_monitor's zones, the same numbers as config/nav2_params.yaml -------------------
# If you change the polygons there, change them here: a mismatch can't cause a crash (the real
# collision_monitor always has the last word), it only makes this module pick moves that then get
# refused.
STRIP_NEAR, STRIP_FAR, STRIP_HALF_WID = 0.34, 0.55, 0.33
ZONE_MIN_POINTS = 3
# corner sweeps while turning LEFT on the spot; turning right is the mirror image (y -> -y)
PIVOT_LEFT_ZONES = (
    ((0.00, 0.30), (0.33, 0.30), (0.26, 0.39), (0.14, 0.45), (0.00, 0.47)),        # front-left corner swings out
    ((0.00, -0.30), (-0.33, -0.30), (-0.26, -0.39), (-0.14, -0.45), (0.00, -0.47)),  # rear-right corner
    ((0.34, 0.00), (0.34, -0.29), (0.39, -0.26), (0.45, -0.14), (0.47, 0.00)),     # front-right corner swings across the front
    ((-0.34, 0.00), (-0.34, 0.29), (-0.39, 0.26), (-0.45, 0.14), (-0.47, 0.00)),   # rear-left corner across the back
)

# ---- the menu of moves: name -> (linear m/s, angular rad/s) -----------------------------------
# Speeds are the slowest that reliably move this skid-steer (tyre scrub): 0.25 m/s, 1.0 rad/s.
# In reverse, a positive turn rate swings the NOSE to the right... no: angular > 0 is always
# counter-clockwise seen from above, whatever the linear speed. Reversing with angular > 0 moves
# the tail to the right and leaves the nose pointing further left.
MOVES = {
    'back':            (-0.25, 0.0),
    'back_nose_left':  (-0.25, 0.7),
    'back_nose_right': (-0.25, -0.7),
    'pivot_left':      (0.0, 1.3),
    'pivot_right':     (0.0, -1.3),
    'fwd':             (0.25, 0.0),
    'fwd_left':        (0.25, 0.7),
    'fwd_right':       (0.25, -0.7),
    # gentle curves: the only way off a wall the rover is alongside. A rectangle can't turn sharply
    # there (the far corner swings INTO the wall); a wide curve peels it away a few cm per second.
    'back_ease_left':  (-0.25, 0.25),
    'back_ease_right': (-0.25, -0.25),
    'fwd_ease_left':   (0.25, 0.25),
    'fwd_ease_right':  (0.25, -0.25),
}


def scan_points(angle_min, angle_increment, ranges, max_range=2.5, min_range=0.05, lidar_x=0.0):
    """LaserScan -> [(x, y)] in base_link, dropping inf/nan and anything outside the range band."""
    pts = []
    for i, r in enumerate(ranges):
        if not (min_range < r < max_range):      # also False for nan
            continue
        a = angle_min + i * angle_increment
        pts.append((lidar_x + r * math.cos(a), r * math.sin(a)))
    return pts


def edge_distance(x, y):
    """Distance from a point to the chassis outline: > 0 outside, < 0 inside."""
    dx, dy = abs(x) - HALF_LEN, abs(y) - HALF_WID
    if dx <= 0.0 and dy <= 0.0:
        return max(dx, dy)
    return math.hypot(max(dx, 0.0), max(dy, 0.0))


def in_polygon(x, y, poly):
    inside = False
    j = len(poly) - 1
    for i in range(len(poly)):
        xi, yi = poly[i]
        xj, yj = poly[j]
        if (yi > y) != (yj > y) and x < (xj - xi) * (y - yi) / (yj - yi) + xi:
            inside = not inside
        j = i
    return inside


_GUARD = None    # rover_guard, when the stack runs guard:=steer (set by use_guard)


def use_guard(on=True):
    """Judge moves the way steer_guard_node does (direction-aware) instead of by collision_monitor's
    fixed zones. With the wrong model the escape keeps asking for moves the safety check refuses."""
    global _GUARD
    if on:
        import rover_guard
        _GUARD = rover_guard
    else:
        _GUARD = None


def move_refused(points, blocked, v, w):
    """Would the safety check refuse (v, w) right now?"""
    if _GUARD is not None:
        return _GUARD.judge(points, v, w)[1] == 'stop'
    return refused(blocked, v, w)


def zones(points):
    """Which of collision_monitor's stop zones have enough points in them right now.
    -> {'fwd': bool, 'back': bool, 'pivot_left': bool, 'pivot_right': bool}, True = that move is refused."""
    if _GUARD is not None:
        return _GUARD.moves_blocked(points)
    fwd = back = 0
    left = [0, 0, 0, 0]
    right = [0, 0, 0, 0]
    for x, y in points:
        if abs(x) > 0.6 or abs(y) > 0.5:
            continue
        if abs(y) <= STRIP_HALF_WID:
            if STRIP_NEAR <= x <= STRIP_FAR:
                fwd += 1
            elif -STRIP_FAR <= x <= -STRIP_NEAR:
                back += 1
        for k, poly in enumerate(PIVOT_LEFT_ZONES):
            if in_polygon(x, y, poly):
                left[k] += 1
            if in_polygon(x, -y, poly):
                right[k] += 1
    n = ZONE_MIN_POINTS
    return {'fwd': fwd >= n, 'back': back >= n,
            'pivot_left': any(c >= n for c in left), 'pivot_right': any(c >= n for c in right)}


def refused(blocked, v, w):
    """Would collision_monitor's stop zones refuse (v, w)? `blocked` comes from zones()."""
    if v > 0.01 and blocked['fwd']:
        return True
    if v < -0.01 and blocked['back']:
        return True
    if abs(v) <= 0.05:
        if w > 0.05 and blocked['pivot_left']:
            return True
        if w < -0.05 and blocked['pivot_right']:
            return True
    return False


def context_key(blocked):
    """A short name for "what is blocked", e.g. 'F-L-' = forward and pivot-left refused. The
    learning table is kept per context: what works wedged nose-first isn't what works side-on."""
    return ''.join(c if blocked[k] else '-' for c, k in
                   (('F', 'fwd'), ('B', 'back'), ('L', 'pivot_left'), ('R', 'pivot_right')))


def pose_after(v, w, t):
    """Where base_link is after driving (v, w) for t seconds, in the starting frame."""
    if abs(w) < 1e-6:
        return v * t, 0.0, 0.0
    th = w * t
    return v / w * math.sin(th), v / w * (1.0 - math.cos(th)), th


def to_frame(px, py, pose):
    """A point of the starting frame, seen from the rover at `pose`."""
    x, y, th = pose
    c, s = math.cos(th), math.sin(th)
    dx, dy = px - x, py - y
    return c * dx + s * dy, -s * dx + c * dy


def rollout(points, v, w, horizon=1.5, step=0.1, margin=0.03, min_hits=2):
    """Drive (v, w) in imagination. -> (seconds until the chassis would come within `margin` of
    at least `min_hits` points, or `horizon`; the pose reached by then).

    A point that is already closer than `margin` (the rover is touching something, or LiDAR noise
    on the edge) only counts if the move brings it CLOSER: moving away from what you touch is free.
    """
    near = [(x, y, edge_distance(x, y)) for x, y in points if math.hypot(x, y) < 1.3]
    t = 0.0
    last_ok = (0.0, 0.0, 0.0)
    while t < horizon - 1e-9:
        t += step
        pose = pose_after(v, w, t)
        hits = 0
        for x, y, d0 in near:
            fx, fy = to_frame(x, y, pose)
            d = edge_distance(fx, fy)
            if d < margin and d < d0 - 0.01:
                hits += 1
                if hits >= min_hits:
                    return t - step, last_ok
        last_ok = pose
    return horizon, last_ok


def clearance(points, pose=(0.0, 0.0, 0.0), cap=0.5):
    """Distance from the chassis outline (at `pose`) to the 2nd nearest point, capped."""
    best = [cap, cap]
    for x, y in points:
        if math.hypot(x - pose[0], y - pose[1]) > cap + 0.5:
            continue
        fx, fy = to_frame(x, y, pose)
        d = max(edge_distance(fx, fy), 0.0)
        if d < best[1]:
            best[1] = d
            best.sort()
    return best[1]


def lane_free(points, pose, heading, length=1.0):
    """How far the rover could roll from `pose` along `heading` (starting-frame angle) before the
    chassis-wide lane has 2+ points in it. Metres, at most `length`."""
    lane_pose = (pose[0], pose[1], heading)
    xs = []
    for x, y in points:
        fx, fy = to_frame(x, y, lane_pose)
        if fx > HALF_LEN and abs(fy) <= HALF_WID + 0.04 and fx - HALF_LEN < length:
            xs.append(fx - HALF_LEN)
    xs.sort()
    return xs[1] if len(xs) >= 2 else length


def widest_opening(points, reach=1.2):
    """With no route to follow: the direction (base_link angle) of the middle of the widest gap in
    the points within `reach`. None when nothing is near."""
    angles = sorted(math.atan2(y, x) for x, y in points if math.hypot(x, y) < reach)
    if len(angles) < 3:
        return None
    best_gap, best_mid = 0.0, 0.0
    for i, a in enumerate(angles):
        b = angles[(i + 1) % len(angles)] + (2 * math.pi if i == len(angles) - 1 else 0.0)
        if b - a > best_gap:
            best_gap, best_mid = b - a, (a + b) / 2.0
    return math.atan2(math.sin(best_mid), math.cos(best_mid))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


# The planner treats the rover as "in collision" when its centre is closer to an obstacle than its
# inscribed radius (half the width, 0.292) plus the costmap padding (0.05), and then finds no route
# at all, from anywhere to anywhere. So "free" also means: centre at least this far from everything.
PLANNER_CLEAR = 0.42


def centre_clear(points, pose=(0.0, 0.0, 0.0), cap=0.6):
    """Distance from the rover's centre (at `pose`) to the 2nd nearest point, capped."""
    best = [cap, cap]
    for x, y in points:
        d = math.hypot(x - pose[0], y - pose[1])
        if d < best[1]:
            best[1] = d
            best.sort()
    return best[1]


def is_free(points, target=None, blocked=None):
    """Nav2 can carry on by itself: its next move is allowed (zones_free) AND the planner will
    plan from here (centre far enough from everything)."""
    return zones_free(points, target, blocked) and centre_clear(points) >= PLANNER_CLEAR


def zones_free(points, target=None, blocked=None):
    """True when Nav2's path follower can carry on by itself: it first turns on the spot towards
    the route if that is more than ~30 deg off, otherwise it drives forward. So "free" = that next
    move is allowed, with a little lane to drive into. `target` = (x, y) of a point on the route
    ~0.8 m along it, in base_link; None = no route known (then: forward must be open)."""
    blocked = blocked or zones(points)
    if target is None:
        return not blocked['fwd'] and lane_free(points, (0.0, 0.0, 0.0), 0.0, 0.6) >= 0.45
    err = math.atan2(target[1], target[0])
    if abs(err) > 0.5:
        return not blocked['pivot_left' if err > 0 else 'pivot_right']
    return not blocked['fwd'] and lane_free(points, (0.0, 0.0, 0.0), err, 0.6) >= 0.45


def choose(points, target=None, learned=None, previous=None):
    """Pick the move. -> (name or None, details).

    target    (x, y) in base_link the rover wants to get to (a point on its route), or None.
    learned   {move name: success rate 0..1} for the current context, from earlier runs.
    previous  the move chosen last time: it gets a small bonus, so the rover doesn't dither.
    None = nothing on the menu is allowed (boxed in on every side).
    """
    blocked = zones(points)
    want = math.atan2(target[1], target[0]) if target is not None else widest_opening(points)
    here = clearance(points)
    table = []
    for name, (v, w) in MOVES.items():
        if move_refused(points, blocked, v, w):
            continue
        t_free, end = rollout(points, v, w)
        if t_free < 0.4:
            continue
        room = clearance(points, end)
        if want is None:
            turn_score, lane = 0.5, lane_free(points, end, end[2])
        else:
            # where the target is seen from the end pose
            if target is not None:
                tx, ty = to_frame(target[0], target[1], end)
                err = math.atan2(ty, tx)
                heading = end[2] + err
            else:
                err = wrap(want - end[2])
                heading = want
            turn_score = 1.0 - abs(err) / math.pi
            lane = lane_free(points, end, heading)
        # what would be allowed from there: the whole point is to make the next move possible
        end_points = [to_frame(x, y, end) for x, y in points if math.hypot(x, y) < 1.6]
        end_blocked = zones(end_points)
        end_target = to_frame(target[0], target[1], end) if target is not None else None
        opened = sum(0.25 for k in end_blocked if blocked[k] and not end_blocked[k])
        if zones_free(end_points, end_target, end_blocked):
            opened += 1.0
        score = (1.2 * min(room, 0.4) / 0.4          # more room around the rover
                 + 1.0 * min(centre_clear(points, end), 0.5) / 0.5   # ... and round its centre (planner)
                 + 1.0 * turn_score                   # nose towards where it wants to go
                 + 0.8 * lane                         # a lane to drive into, that way
                 + 0.3 * (t_free / 1.5)               # the move itself has room to run
                 + opened)                            # it un-blocks something
        if room < here - 0.02:
            score -= 0.6                              # never trade away the little room it has
        if v > 0 and blocked['pivot_left'] and blocked['pivot_right'] and lane < 0.3:
            score -= 0.5                              # don't nose deeper into a pocket
        rate = (learned or {}).get(name)
        if rate is not None:
            score *= 0.6 + 0.8 * rate                 # 0.6x for "never worked here" .. 1.4x for "always"
            score -= 3.0 * max(0.0, 0.4 - rate)       # failed 3+ times and never worked: clearly behind the others
        if name == previous:
            score += 0.25
        table.append((score, name, round(t_free, 2), round(room, 2), round(lane, 2)))
    table.sort(reverse=True)
    details = {'context': context_key(blocked), 'clearance': round(here, 2),
               'options': [(n, round(s, 2), t, r, l) for s, n, t, r, l in table]}
    return (table[0][1] if table else None), details


# ---- scan vs map (used to check a loaded map) ---------------------------------------------------

def scan_map_agreement(points, pose, grid, width, height, resolution, origin, occupied=65, reach=1):
    """Share (0..1) of LiDAR points that land on or next to an occupied map cell when the rover is
    at `pose` = (x, y, yaw) in the map. ~0.8+ = the map and the rover's position fit; ~0.3 = the
    rover is somewhere else than the map thinks. grid: row-major occupancy list (-1, 0..100)."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    ox, oy = origin
    hit = total = 0
    for x, y in points:
        mx = int((pose[0] + c * x - s * y - ox) / resolution)
        my = int((pose[1] + s * x + c * y - oy) / resolution)
        if not (reach <= mx < width - reach and reach <= my < height - reach):
            continue
        total += 1
        found = False
        for dy in range(-reach, reach + 1):
            row = (my + dy) * width
            for dx in range(-reach, reach + 1):
                if grid[row + mx + dx] >= occupied:
                    found = True
                    break
            if found:
                break
        hit += found
    return (hit / total if total else 0.0), total
