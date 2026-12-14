#!/usr/bin/env python3
"""Direction-aware collision check: the geometry. No ROS in here (tests: sim/test_guard.py).

Why this exists
    Until 11/12 the stop logic was collision_monitor's fixed zones: a strip ahead of the bumper
    that refused EVERY forward command while 3 LiDAR points were in it, whatever the steering.
    Facing a wall at an angle, "forward and left" (which steers clear) was refused exactly like
    "straight at it", and the only way out was to reverse. Same in auto: Nav2 asked for the
    correction, the strip refused it, the rover sat, backed up, tried again.

The rule
    Play the command forward (the rover is a 0.66 x 0.584 m rectangle following an arc) for
    `horizon` seconds. A LiDAR point is a problem only if, during that motion, it ends up inside
    the safety box round the chassis AND closer to the chassis than it is now. So:
      - driving at something            -> slowed in proportion to the time left, then stopped
      - steering round it               -> allowed, as long as the arc really clears
      - backing or turning away         -> always allowed, even when touching
      - driving along a wall            -> allowed (the wall gets no closer)
      - turning a corner into something -> stopped, the other way round allowed

    The motors are open-loop: asked 0.40 m/s the rover does about 0.53, and a turn on the spot
    delivers about half the asked rate. A move is only "safe" if it is safe for both the asked turn
    rate and half of it, at 1.3 x the asked speed.

Frames: base_link at the moment of the scan: x forward, y left, metres, radians.
"""
import math

import numpy as np

DEFAULTS = {
    'half_len': 0.33,       # base_link to the front / rear edge
    'half_wid': 0.292,      # base_link to the outside of the wheels
    'margin_travel': 0.15,  # m kept clear ahead of the leading edge (front going forward, rear reversing)
    'margin_side': 0.04,    # m kept clear everywhere else (the planner's own clearance is 5 cm)
    'horizon': 1.0,         # s played forward; something reached later than this doesn't slow the rover
    'step': 0.1,            # s
    'lin_gain': 1.3,        # real speed / asked speed, straight (measured 11/12: 0.53 at 0.40)
    'ang_gains': (1.0, 0.5),  # real turn rate / asked: checked for both (measured ~0.5 on the spot)
    'min_points': 2,        # LiDAR points that must be in the way (one stray point decides nothing)
    'closer_by': 0.02,      # m a point must get closer before it counts (noise on something touching)
    'v_floor': 0.20,        # m/s: a slowed command is never below what gets the wheels turning (0.15 only hummed, 11/12 evening)
    'w_floor': 1.2,         # rad/s: ... same for a turn on the spot (0.9 barely turned the rover on the lab floor)
    'react': 0.35,          # s between something being there and the motors acting on it (scan age + lag)
    'reach': 2.2,           # m: points further than this can't be reached within the horizon
}


def config(**over):
    cfg = dict(DEFAULTS)
    cfg.update({k: v for k, v in over.items() if v is not None})
    return cfg


def as_points(points):
    """[(x, y)] or an N x 2 array -> N x 2 float array (N may be 0)."""
    p = np.asarray(points, dtype=float)
    return p.reshape(-1, 2) if p.size else np.zeros((0, 2))


def scan_points(angle_min, angle_increment, ranges, lidar_x=0.0, max_range=2.2, min_range=0.05):
    """LaserScan -> N x 2 array in base_link, without inf/nan and anything outside the range band."""
    r = np.asarray(ranges, dtype=float)
    a = angle_min + np.arange(r.size) * angle_increment
    ok = np.isfinite(r) & (r > min_range) & (r < max_range)
    r, a = r[ok], a[ok]
    return np.stack((lidar_x + r * np.cos(a), r * np.sin(a)), axis=1)


def edge_distance(p, cfg):
    """Distance from each point to the chassis outline (0 inside)."""
    dx = np.abs(p[:, 0]) - cfg['half_len']
    dy = np.abs(p[:, 1]) - cfg['half_wid']
    return np.hypot(np.maximum(dx, 0.0), np.maximum(dy, 0.0))


def pose_after(v, w, t):
    """Where base_link is after driving (v, w) for t seconds, in the starting frame."""
    if abs(w) < 1e-6:
        return v * t, 0.0, 0.0
    th = w * t
    return v / w * math.sin(th), v / w * (1.0 - math.cos(th)), th


def seen_from(p, pose):
    """Points of the starting frame, seen from the rover at `pose`."""
    x, y, th = pose
    c, s = math.cos(th), math.sin(th)
    dx, dy = p[:, 0] - x, p[:, 1] - y
    return np.stack((c * dx + s * dy, -s * dx + c * dy), axis=1)


def time_to_contact(points, v, w, cfg=DEFAULTS):
    """Seconds the command (v, w) can run before `min_points` LiDAR points are inside the safety
    box and closer to the chassis than they are now. `horizon` = nothing in the way.
    -> (seconds, number of points in the way at that moment)"""
    p = as_points(points)
    horizon, step = cfg['horizon'], cfg['step']
    if p.shape[0] == 0 or (abs(v) < 0.01 and abs(w) < 0.05):
        return horizon, 0
    p = p[np.hypot(p[:, 0], p[:, 1]) < cfg['reach']]
    if p.shape[0] == 0:
        return horizon, 0
    d0 = edge_distance(p, cfg)
    # the travel margin only on the end that leads, and only as far as the rover is really
    # travelling: a turn on the spot keeps the small margin all round
    lead = cfg['margin_side'] + (cfg['margin_travel'] - cfg['margin_side']) * min(1.0, abs(v) / 0.15)
    front = cfg['half_len'] + (lead if v > 0.0 else cfg['margin_side'])
    rear = cfg['half_len'] + (lead if v < 0.0 else cfg['margin_side'])
    side = cfg['half_wid'] + cfg['margin_side']
    steps = int(round(horizon / step))
    best, hits = horizon, 0
    box_now = (p[:, 0] <= front) & (p[:, 0] >= -rear) & (np.abs(p[:, 1]) <= side)
    for gain in cfg['ang_gains']:
        # Already inside the box: does the move take the chassis TOWARDS those points? Judged over
        # the first 6 cm of motion, not over time, so a slow command can't creep in unnoticed.
        if box_now.any():
            pace = max(abs(v) * cfg['lin_gain'], 0.45 * abs(w) * gain, 1e-6)
            q = seen_from(p[box_now], pose_after(v * cfg['lin_gain'], w * gain, 0.06 / pace))
            n = int(np.count_nonzero(edge_distance(q, cfg) < d0[box_now] - cfg['closer_by']))
            if n >= cfg['min_points']:
                return 0.0, n
        for k in range(1, steps + 1):
            t = k * step
            if t - step >= best:
                break
            q = seen_from(p, pose_after(v * cfg['lin_gain'], w * gain, t))
            in_box = (q[:, 0] <= front) & (q[:, 0] >= -rear) & (np.abs(q[:, 1]) <= side)
            n = int(np.count_nonzero(in_box & (edge_distance(q, cfg) < d0 - cfg['closer_by'])))
            if n >= cfg['min_points']:
                best, hits = t - step, n
                break
    return best, hits


def judge(points, v, w, cfg=DEFAULTS, slow_down=True, check_turns=True):
    """What may be sent for the asked command. -> (scale 0..1, rule, seconds to contact)
    rule: 'clear' (untouched), 'slow' (something on the path, time to spare), 'stop' (the move
    itself would bring the chassis into something), 'idle' (nothing asked)."""
    if abs(v) < 0.01 and abs(w) < 0.05:
        return 1.0, 'idle', cfg['horizon']
    if not check_turns and abs(v) < 0.05:
        return 1.0, 'clear', cfg['horizon']         # "block turns near obstacles" switched off
    t, _ = time_to_contact(points, v, w, cfg)
    if t >= cfg['horizon'] - 1e-9:
        return 1.0, 'clear', t
    if t < cfg['step'] - 1e-9:
        return 0.0, 'stop', t
    if not slow_down:
        # "slow down near obstacles" switched off: full speed until it has to stop
        return (0.0, 'stop', t) if t < cfg['react'] else (1.0, 'clear', t)
    scale = t / cfg['horizon']
    # never slower than what moves this chassis: below that the motors only hum and the rover
    # would stop short of everything it approaches
    floor = cfg['v_floor'] / abs(v) if abs(v) >= 0.1 else cfg['w_floor'] / max(abs(w), 1e-6)
    scale = min(1.0, max(scale, floor))
    # At the speed actually sent, contact is t / scale away. Under the reaction time (the scan is
    # up to 0.37 s old and the motors coast) slowing is no longer enough: stop here.
    if t / scale < cfg['react']:
        return 0.0, 'stop', t
    return scale, 'slow', t


def moves_blocked(points, cfg=DEFAULTS):
    """The four plain moves, for the supervisor's picture of what is refused right now.
    -> {'fwd': bool, 'back': bool, 'pivot_left': bool, 'pivot_right': bool}"""
    p = as_points(points)
    return {name: judge(p, v, w, cfg)[1] == 'stop'
            for name, (v, w) in (('fwd', (0.25, 0.0)), ('back', (-0.25, 0.0)),
                                 ('pivot_left', (0.0, 1.3)), ('pivot_right', (0.0, -1.3)))}


class Guard:
    """The check plus what keeps its verdict steady from one scan to the next.

    - A refused move stays refused for `hold` seconds (LiDAR points hover round the limit and the
      motors got on-off-on-off: the stutter). Asking for another direction starts afresh.
    - Steering out: when "forward and left" is refused but turning left on the spot is safe, the
      rover gets the turn alone. The nose swings clear, the arc becomes safe, and the forward part
      comes back by itself. That is the correction a driver (or Nav2) was asking for; before, the
      whole command was thrown away and the rover had to be reversed out.
    - A slowed command speeds up again gradually.
    """

    def __init__(self, cfg=None, hold=0.4, rise=2.0):
        self.cfg = cfg or dict(DEFAULTS)
        self.hold, self.rise = hold, rise
        self.way = (0, 0)
        self.refused_until = 0.0
        self.scale = 1.0
        self.at = 0.0

    def filter(self, points, v, w, now, slow_down=True, check_turns=True):
        """-> (v out, w out, rule, seconds to contact). rule: idle | clear | slow | ease | steer | stop"""
        cfg = self.cfg
        way = ((v > 0.02) - (v < -0.02), (w > 0.1) - (w < -0.1))
        if way != self.way:
            self.way, self.refused_until, self.scale, self.at = way, 0.0, 1.0, now
        p = as_points(points)
        scale, rule, t = judge(p, v, w, cfg, slow_down, check_turns)
        if rule == 'idle':
            self.scale, self.at = 1.0, now
            return v, w, rule, t
        if rule == 'stop':
            self.refused_until = now + self.hold
        if now < self.refused_until:
            self.scale, self.at = 0.0, now
            if abs(v) >= 0.05 and abs(w) >= 0.3:
                # first a gentler curve the same way: it keeps the rover rolling, and it is what
                # gets it off a wall it is alongside (a sharp turn away swings the tail INTO the
                # wall; half the turn peels it off). In hallways and doorways on 11/12 the sharp
                # arc was refused and the rover got a turn on the spot it could barely do.
                s1, r1, t1 = judge(p, v, 0.5 * w, cfg, slow_down, check_turns)
                if r1 != 'stop':
                    return v * s1, 0.5 * w * s1, 'ease', t1
                turn = math.copysign(max(abs(w), cfg['w_floor']), w)
                s2, r2, t2 = judge(p, 0.0, turn, cfg, slow_down, check_turns)
                if r2 != 'stop':
                    return 0.0, turn * s2, 'steer', t2
            return 0.0, 0.0, 'stop', t
        limit = max(self.scale, 0.4) + self.rise * max(0.0, now - self.at)
        if scale > limit:
            scale, rule = limit, 'slow'
        self.scale, self.at = scale, now
        return v * scale, w * scale, rule, t
