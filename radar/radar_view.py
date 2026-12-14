#!/usr/bin/env -S uv run --script
# /// script
# requires-python = ">=3.10"
# dependencies = ["pyserial>=3.5", "matplotlib>=3.8"]
# ///
"""Live top-down view of the LD2450's targets, with optional CSV logging.

    uv run radar_view.py                       # finds the USB-UART adapter by itself
    uv run radar_view.py /dev/ttyUSB0          # or COM5 on Windows
    uv run radar_view.py --csv runs/2m.csv     # also log every target to a CSV
    uv run radar_view.py --demo                # fake targets, no radar needed
    uv run radar_view.py --flip-x              # if stepping right moves the dot left
    uv run radar_view.py --flip-y              # radar at the top: as seen standing in front of it
    uv run radar_view.py --single              # track 1 person instead of up to 3

On start it sets the radar to track up to 3 people and turns off any zone
filter, so you don't have to remember to.

Filled dot = in the radar's latest frame. A new target only appears after
--confirm frames in a row (default 2, 0.2 s), so one-frame ghosts don't flash.
Hollow ring = the radar dropped that person within the last --hold seconds
(usually because they stopped moving).

When you close the window it prints each slot's average distance and angle for
the run. For the distance test, do one run per tape mark.
"""
import argparse
import collections
import csv
import math
import statistics
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))  # find ld2450.py from any folder
import ld2450  # noqa: E402

COLORS = {1: '#0072B2', 2: '#D55E00', 3: '#009E73'}  # Okabe-Ito: blue, vermillion, green
FOV = 60  # degrees each side of straight ahead


class FakeRadar:
    """Makes LD2450 bytes for two people walking around, and parses them like the real thing."""
    port = 'demo'

    def __init__(self):
        self.reader = ld2450.FrameReader()
        self.t0 = self.next = None
        self.bytes_in = 0

    def poll(self):
        if self.next is None:  # start the clock on the first poll, not at creation
            self.t0 = self.next = time.monotonic()
        frames = []
        while time.monotonic() >= self.next:
            t = self.next - self.t0
            self.next += 0.1
            a = 0.6 * math.sin(t / 3)
            walker = (3 * math.sin(a), 3 * math.cos(a), 0.3 * math.cos(t / 3), 0.32)
            pacer = (-1.2, 4 + math.sin(t / 2), 0.5 * math.cos(t / 2), 0.32)
            data = ld2450.encode_frame([walker, pacer if int(t) % 20 < 15 else None])
            self.bytes_in += len(data)
            frames += self.reader.feed(data)
        return frames

    def close(self):
        pass


class RadarView:
    """matplotlib with blitting: the rings and axes are drawn once, and each tick
    redraws only the dots and text. A full redraw took about 50 ms a frame, which
    made the view lag behind the radar."""

    def __init__(self, radar, csv_path=None, trail=2.0, max_range=6.0, flip_x=False,
                 hold=3.0, confirm=2, title='', flip_y=False):
        import matplotlib.pyplot as plt
        from matplotlib.patches import Arc

        self.radar, self.trail = radar, trail
        self.tracker = ld2450.Tracker(confirm, hold)
        self.flip = -1 if flip_x else 1
        self.rate = ld2450.Rate()
        self.fps = ld2450.Rate()  # screen redraws, to tell GUI lag from radar lag
        self.trails = {s: collections.deque() for s in COLORS}
        self.samples = {s: [] for s in COLORS}
        self.frames = 0
        self.t0 = self.last_frame = time.monotonic()

        self.csv_file = self.csv = None
        if csv_path:
            Path(csv_path).parent.mkdir(parents=True, exist_ok=True)
            self.csv_file = open(csv_path, 'w', newline='')
            self.csv = csv.writer(self.csv_file)
            self.csv.writerow(['time_s', 'slot', 'x_m', 'y_m', 'distance_m', 'angle_deg',
                               'speed_mps', 'resolution_m'])
        self.csv_path = csv_path

        self.fig, ax = plt.subplots(figsize=(9, 5.5))
        self.fig.subplots_adjust(left=0.07, right=0.98, bottom=0.09, top=0.94)
        self.ax = ax
        r = max_range
        side = r * math.sin(math.radians(FOV)) + 0.5
        ax.set_xlim(-side, side)
        ax.set_ylim(*((r + 0.4, -0.4) if flip_y else (-0.4, r + 0.4)))  # flip_y: radar at the top
        self.label_dy = -0.15 if flip_y else 0.15  # keep labels on the far side of the dot
        ax.set_aspect('equal')
        ax.set_xlabel('x (m), sideways')
        ax.set_ylabel('y (m), out from the radar')
        log = f' · logging to {Path(csv_path).name}' if csv_path else ''
        ax.set_title(f'LD2450 on {radar.port}{title}{log}', fontsize=10)
        for d in range(1, int(r) + 1):
            ax.add_patch(Arc((0, 0), 2 * d, 2 * d, theta1=90 - FOV, theta2=90 + FOV,
                             color='0.8', lw=0.8))
            ax.text(0.05, d + 0.05, f'{d} m', color='0.55', fontsize=8)
        for sign in (-1, 1):
            a = math.radians(sign * FOV)
            ax.plot([0, r * math.sin(a)], [0, r * math.cos(a)], color='0.75', lw=1, ls='--')
        ax.plot([0], [0], marker='v' if flip_y else '^', ms=12, color='0.25')

        anim = {'animated': True}
        self.dots, self.rings, self.lines, self.labels = {}, {}, {}, {}
        for s, c in COLORS.items():
            (self.lines[s],) = ax.plot([], [], color=c, lw=2, alpha=0.35, **anim)
            (self.dots[s],) = ax.plot([], [], 'o', ms=13, color=c, label=f'T{s}', **anim)
            (self.rings[s],) = ax.plot([], [], 'o', ms=13, mfc='none', mew=2, color=c, alpha=0.6,
                                       **anim)
            self.labels[s] = ax.text(0, 0, '', color=c, fontsize=9, fontweight='bold', **anim)
        ax.legend(loc='upper right')
        self.count = ax.text(0.01, 0.98, '', transform=ax.transAxes, va='top', fontsize=16,
                             fontweight='bold', **anim)
        self.info = ax.text(0.01, 0.90, '', transform=ax.transAxes, va='top', fontsize=9,
                            color='0.35', **anim)
        self.status = ax.text(0, r * 0.5, '', ha='center', color='#B00020', fontsize=11, **anim)
        self.artists = [*self.lines.values(), *self.rings.values(), *self.dots.values(),
                        *self.labels.values(), self.count, self.info, self.status]

        self.anim = None
        self.fig.canvas.mpl_connect('close_event', lambda _e: self.close())

    def update(self, _i=None):
        now = time.monotonic()
        self.fps.tick(now)
        for targets in self.radar.poll():
            self.frames += 1
            self.rate.tick(now)
            self.last_frame = now
            self.tracker.update(targets, now)
            for t in targets:
                self.trails[t.slot].append((now, self.flip * t.x, t.y))
                self.samples[t.slot].append(t)
                if self.csv:
                    self.csv.writerow([f'{now - self.t0:.3f}', t.slot, f'{t.x:.3f}', f'{t.y:.3f}',
                                       f'{t.distance:.3f}', f'{t.angle:.1f}', f'{t.speed:.2f}',
                                       f'{t.resolution:.3f}'])

        tracks = {tr.target.slot: tr for tr in self.tracker.tracks(now)}
        for s in COLORS:
            trail = self.trails[s]
            while trail and now - trail[0][0] > self.trail:
                trail.popleft()
            self.lines[s].set_data([p[1] for p in trail], [p[2] for p in trail])

            tr = tracks.get(s)
            live = tr is not None and tr.live
            here = ([self.flip * tr.target.x], [tr.target.y]) if tr else ([], [])
            self.dots[s].set_data(*(here if live else ([], [])))
            self.rings[s].set_data(*(here if tr and not live else ([], [])))
            if tr is None:
                self.labels[s].set_text('')
                continue
            t = tr.target
            self.labels[s].set_position((self.flip * t.x + 0.2, t.y + self.label_dy))
            self.labels[s].set_text(f'T{s} {t.distance:.2f} m {self.flip * t.angle:+.0f}°\n'
                                    + (f'{t.speed:+.2f} m/s' if live else f'last seen {tr.age:.1f} s ago'))

        n = sum(tr.live for tr in tracks.values())
        held = len(tracks) - n
        self.count.set_text(f'{n} {"person" if n == 1 else "people"} moving'
                            + (f' · {held} stopped?' if held else ''))
        self.info.set_text(f'radar {self.rate.hz:.1f} Hz · screen {self.fps.hz:.0f} fps · '
                           f'{self.frames} frames')
        quiet = now - self.last_frame > 2
        self.status.set_text(f'no data for {now - self.last_frame:.0f} s\n'
                             f'{ld2450._no_data_hint(self.radar)}' if quiet else '')
        return self.artists

    def run(self):
        import matplotlib.pyplot as plt
        from matplotlib.animation import FuncAnimation
        self.anim = FuncAnimation(self.fig, self.update, interval=20, blit=True,
                                  cache_frame_data=False)
        plt.show()

    def close(self):
        if self.csv_file and not self.csv_file.closed:
            self.csv_file.close()
        self.radar.close()

    def summary(self):
        lines = [f'{self.frames} frames in {time.monotonic() - self.t0:.0f} s']
        for s, ts in self.samples.items():
            if not ts:
                continue
            d = [t.distance for t in ts]
            a = [self.flip * t.angle for t in ts]
            sd = lambda v: statistics.pstdev(v) if len(v) > 1 else 0.0  # noqa: E731
            lines.append(f'T{s}: {len(ts)} samples, distance {statistics.fmean(d):.2f} m '
                         f'± {sd(d):.2f}, angle {statistics.fmean(a):+.1f}° ± {sd(a):.1f}°')
        return '\n'.join(lines)


def main():
    ap = argparse.ArgumentParser(description='Live plot of HLK-LD2450 radar targets.')
    ap.add_argument('port', nargs='?', help='serial port (default: find the USB-UART adapter)')
    ap.add_argument('--csv', metavar='FILE', help='also log every target to this CSV file')
    ap.add_argument('--demo', action='store_true', help='fake targets, no radar needed')
    ap.add_argument('--flip-x', action='store_true', help='mirror left/right')
    ap.add_argument('--flip-y', action='store_true',
                    help='radar at the top of the map, looking down the screen')
    ap.add_argument('--single', action='store_true', help='track 1 person instead of up to 3')
    ap.add_argument('--multi', action='store_true', help=argparse.SUPPRESS)  # the default now
    ap.add_argument('--hold', type=float, default=3.0,
                    help='seconds to keep a hollow "last seen" ring after the radar drops someone')
    ap.add_argument('--confirm', type=int, default=2,
                    help='frames in a row before a new target is shown (1 = show everything)')
    ap.add_argument('--trail', type=float, default=2.0, help='seconds of trail behind each dot')
    ap.add_argument('--range', type=float, default=6.0, help='plot range in metres')
    args = ap.parse_args()

    title = ''
    if args.demo:
        radar = FakeRadar()
    else:
        import serial
        try:
            radar = ld2450.LD2450(args.port, timeout=0)
        except (ld2450.RadarError, serial.SerialException) as e:
            sys.exit(f'error: {e}')
        print(ld2450.describe_setup(radar, multi=not args.single), file=sys.stderr)
        if radar.info:
            title = f' · firmware {radar.info["firmware"]} · tracking up to {1 if args.single else 3}'

    view = RadarView(radar, args.csv, args.trail, args.range, args.flip_x, args.hold,
                     args.confirm, title, args.flip_y)
    try:
        view.run()
    except KeyboardInterrupt:
        pass
    finally:
        view.close()
        print(view.summary())


if __name__ == '__main__':
    main()
