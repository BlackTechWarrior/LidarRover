#!/usr/bin/env -S uv run --script
# /// script
# requires-python = ">=3.10"
# dependencies = ["pyserial>=3.5"]
# ///
"""HLK-LD2450 24 GHz mmWave radar: serial reader and frame parser.

No ROS imports, so the rover's ROS node can import this file unchanged.
Needs only pyserial; `uv run` installs it from the block above.

Run it by itself to print what the radar sees:
    uv run ld2450.py                  # finds the USB-UART adapter by itself
    uv run ld2450.py /dev/ttyUSB0     # or COM5 on Windows
    uv run ld2450.py --raw            # hex dump: check wiring and baud
    uv run ld2450.py --single         # track 1 person instead of up to 3

Every start puts the radar in a known state (see LD2450.setup): up to 3 targets,
no zone filter. Don't rely on settings saved in the radar.

Coordinates are the radar's own, in metres: y points straight out of the radar
face, x is sideways. Step to one side and watch which way x goes; on the rover,
ROS base_link forward = y and left = +x or -x depending on what you see.

Data frame (30 bytes, about 10 per second):
    AA FF 03 00 | target 1 | target 2 | target 3 | 55 CC
Each target is 4 little-endian uint16: x (mm), y (mm), speed (cm/s), distance
resolution (mm). x, y and speed use a sign bit, not two's complement: bit 15
set means positive, clear means negative, the low 15 bits are the size.
An unused slot is all zeros. Speed > 0 means moving away from the radar.

Mounting (Hi-Link manual V1.00, section 7, figure 6): antenna side facing the
people, LONG EDGE VERTICAL (the end with the 2x2 patch group up). Its two
receive antennas then sit side by side, which is how it measures left/right.
With the long edge horizontal it measures up/down instead and x is garbage.
Hold it rigid; keep moving things (the LiDAR!) out from behind it too, the
back of the board also picks up motion. Manual says 1.5-2 m high on a wall.

What the radar can and can't do (from Hi-Link's notes and user reports):
  - It tracks MOVING people. Someone standing still fades out after a few
    seconds; it is not a still-presence sensor like the LD2410.
  - Distance (y) is measured directly and is solid. Sideways position (x) comes
    from the angle between two receive antennas: less precise, and walking
    straight across at a fixed distance is its weakest case.
  - Two people at about the same distance can merge into one target. They
    separate best when they're at different distances (1 m or more apart).
"""
import argparse
import collections
import contextlib
import math
import struct
import sys
import time
from dataclasses import dataclass

BAUD = 256000
HEADER = b'\xAA\xFF\x03\x00'
TAIL = b'\x55\xCC'
FRAME_LEN = 30
MAX_RANGE = 8.5  # m; the radar is rated to 8 m, anything past this is a corrupted frame

# Command frames (config mode): FD FC FB FA | len | command word | value | 04 03 02 01
CMD_HEADER = b'\xFD\xFC\xFB\xFA'
CMD_TAIL = b'\x04\x03\x02\x01'
CMD_ENABLE_CONFIG = 0x00FF
CMD_END_CONFIG = 0x00FE
CMD_SINGLE_TARGET = 0x0080
CMD_MULTI_TARGET = 0x0090
CMD_QUERY_MODE = 0x0091
CMD_VERSION = 0x00A0
CMD_QUERY_ZONE = 0x00C1
CMD_SET_ZONE = 0x00C2
ZONE_TYPES = {0: 'off', 1: 'only inside zones', 2: 'ignore inside zones'}

# USB-UART chips the radar is likely to sit behind, for find_port()
ADAPTERS = {
    (0x10C4, 0xEA60): 'CP210x',
    (0x1A86, 0x7523): 'CH340',
    (0x1A86, 0x55D4): 'CH9102',
    (0x0403, 0x6001): 'FTDI',
}


class RadarError(Exception):
    pass


@dataclass(frozen=True)
class Target:
    slot: int          # 1-3, the radar's tracking slot
    x: float           # m, sideways
    y: float           # m, out from the radar face
    speed: float       # m/s, > 0 moving away, < 0 coming closer
    resolution: float  # m, the distance gate size the radar reports

    @property
    def distance(self):
        return math.hypot(self.x, self.y)

    @property
    def angle(self):
        """Degrees off straight ahead, same sign as x."""
        return math.degrees(math.atan2(self.x, self.y))


def _signed(raw):
    return raw - 0x8000 if raw & 0x8000 else -raw


def _unsigned(value):
    return 0x8000 | value if value >= 0 else -value


def parse_frame(frame):
    """One 30-byte data frame -> list of Targets (empty slots left out).
    Data frames have no checksum, so a target that can't be real (behind the radar,
    or past its range) is dropped as a corrupted read."""
    if len(frame) != FRAME_LEN or frame[:4] != HEADER or frame[-2:] != TAIL:
        raise ValueError('not an LD2450 data frame')
    targets = []
    for i in range(3):
        x, y, speed, res = struct.unpack_from('<4H', frame, 4 + 8 * i)
        if not (x or y or speed or res):
            continue
        t = Target(i + 1, _signed(x) / 1000, _signed(y) / 1000, _signed(speed) / 100, res / 1000)
        if 0 < t.y and t.distance <= MAX_RANGE:
            targets.append(t)
    return targets


def encode_frame(targets):
    """The reverse of parse_frame, for tests and the viewer's --demo.
    targets: up to 3 (x_m, y_m, speed_mps, resolution_m) tuples, or None for an empty slot."""
    body = b''
    for t in (list(targets) + [None] * 3)[:3]:
        if t is None:
            body += bytes(8)
        else:
            x, y, speed, res = t
            body += struct.pack('<4H', _unsigned(round(x * 1000)), _unsigned(round(y * 1000)),
                                _unsigned(round(speed * 100)), round(res * 1000))
    return HEADER + body + TAIL


class FrameReader:
    """Turns a byte stream into frames. Reads can split a frame anywhere."""

    def __init__(self):
        self.buf = bytearray()
        self.bad = 0  # header found but the tail was wrong

    def feed(self, data):
        """Add bytes; return a list of frames, each a list of Targets."""
        self.buf += data
        frames = []
        while True:
            i = self.buf.find(HEADER)
            if i < 0:
                # keep a possible partial header at the end
                del self.buf[:max(0, len(self.buf) - (len(HEADER) - 1))]
                return frames
            del self.buf[:i]
            if len(self.buf) < FRAME_LEN:
                return frames
            if self.buf[FRAME_LEN - 2:FRAME_LEN] != TAIL:
                self.bad += 1
                del self.buf[:1]  # not a real frame start; search again
                continue
            frames.append(parse_frame(bytes(self.buf[:FRAME_LEN])))
            del self.buf[:FRAME_LEN]


@dataclass(frozen=True)
class Track:
    target: Target  # where the radar last put this person
    live: bool      # True if they're in the latest frame, False if being held
    age: float      # s since the radar last reported them


class Tracker:
    """Smooths the radar's flicker before anything acts on it.

    - A slot has to appear in `confirm` frames in a row before it counts, so a
      one-frame ghost never shows up.
    - Once confirmed, a person is kept for `hold` seconds after the radar last
      reported them. That bridges dropouts, mostly people who stopped moving.

    At about 10 frames/s, confirm=2 adds 0.1 s of delay.
    """

    def __init__(self, confirm=2, hold=3.0):
        self.confirm, self.hold = confirm, hold
        self.streak = {}     # slot -> frames in a row it has been reported
        self.confirmed = {}  # slot -> (Target, time last reported)
        self.latest = set()  # slots in the latest frame

    def update(self, targets, now=None):
        """Feed one frame (a list of Targets)."""
        now = time.monotonic() if now is None else now
        self.latest = {t.slot for t in targets}
        for slot in list(self.streak):
            if slot not in self.latest:
                del self.streak[slot]
        for t in targets:
            self.streak[t.slot] = self.streak.get(t.slot, 0) + 1
            if self.streak[t.slot] >= self.confirm or t.slot in self.confirmed:
                self.confirmed[t.slot] = (t, now)

    def tracks(self, now=None):
        """The people to show or act on right now, by slot."""
        now = time.monotonic() if now is None else now
        out = []
        for slot, (t, seen) in sorted(self.confirmed.items()):
            if now - seen > self.hold:
                del self.confirmed[slot]
            else:
                out.append(Track(t, slot in self.latest, now - seen))
        return out


class Rate:
    """Frames per second over the last couple of seconds."""

    def __init__(self, window=2.0):
        self.window = window
        self.stamps = collections.deque()

    def tick(self, now=None):
        now = time.monotonic() if now is None else now
        self.stamps.append(now)
        while self.stamps and now - self.stamps[0] > self.window:
            self.stamps.popleft()

    @property
    def hz(self):
        if len(self.stamps) < 2:
            return 0.0
        span = self.stamps[-1] - self.stamps[0]
        return (len(self.stamps) - 1) / span if span > 0 else 0.0


def find_port():
    """The one USB-UART adapter plugged in; raises RadarError if there are none or several."""
    from serial.tools import list_ports
    found = [p for p in list_ports.comports() if (p.vid, p.pid) in ADAPTERS]
    if len(found) == 1:
        return found[0].device
    if not found:
        raise RadarError('no USB-UART adapter found. Is it plugged in? Or pass the port, '
                         'e.g. /dev/ttyUSB0 or COM5')
    names = ', '.join(f'{p.device} ({ADAPTERS[(p.vid, p.pid)]})' for p in found)
    raise RadarError(f'several adapters found ({names}); pass the radar\'s port')


def open_serial(port, baud=BAUD, timeout=0.1):
    """serial.Serial at any baud. pyserial 3.5 can't set 256000 on newer glibc (Arch, 2025+):
    termios rejects its BOTHER speed with EINVAL. So on Linux, open at a standard rate and
    set the real one with the kernel's TCSETS2 ioctl, which is what pyserial meant to do."""
    import serial
    try:
        return serial.Serial(port, baud, timeout=timeout)
    except Exception:
        if not sys.platform.startswith('linux'):
            raise

    class AnyBaud(serial.Serial):
        # pyserial re-applies every port setting whenever one changes (even
        # ser.timeout), which would put the port back at 115200. Re-set ours after.
        def _reconfigure_port(self, *args, **kwargs):
            super()._reconfigure_port(*args, **kwargs)
            _set_baud_termios2(self.fd, baud)

    ser = AnyBaud(port, 115200, timeout=timeout)
    ser.reset_input_buffer()
    return ser


def _set_baud_termios2(fd, baud):
    import array
    import fcntl
    tcgets2, tcsets2, bother, cbaud = 0x802C542A, 0x402C542B, 0o010000, 0o010017  # x86-64 and arm64
    attrs = array.array('i', [0] * 64)  # struct termios2: c_cflag is [2], ispeed [9], ospeed [10]
    fcntl.ioctl(fd, tcgets2, attrs)
    attrs[2] = (attrs[2] & ~cbaud) | bother
    attrs[9] = attrs[10] = baud
    fcntl.ioctl(fd, tcsets2, attrs)


def get_baud(ser):
    """The speed the kernel is really using (Linux), for checking open_serial."""
    import array
    import fcntl
    attrs = array.array('i', [0] * 64)
    fcntl.ioctl(ser.fd, 0x802C542A, attrs)
    return attrs[10]


class LD2450:
    def __init__(self, port=None, baud=BAUD, timeout=0.1):
        self.port = port or find_port()
        self.ser = open_serial(self.port, baud, timeout)
        self.reader = FrameReader()
        self.bytes_in = 0
        self.info = {}  # filled in by setup()

    def poll(self):
        """Frames that have arrived since the last call. Waits at most `timeout`."""
        data = self.ser.read(self.ser.in_waiting or 1)
        self.bytes_in += len(data)
        return self.reader.feed(data)

    def frames(self):
        """Yields each frame (a list of Targets) forever."""
        while True:
            yield from self.poll()

    def command(self, word, value=b'', timeout=1.0):
        """Send one config command; return the ack's payload. Raises RadarError on no/failed ack."""
        body = struct.pack('<H', word) + value
        self.ser.reset_input_buffer()  # drop streamed data frames so the ack is easy to find
        self.ser.write(CMD_HEADER + struct.pack('<H', len(body)) + body + CMD_TAIL)
        buf = bytearray()
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            n = self.ser.in_waiting
            if not n:
                time.sleep(0.005)
                continue
            buf += self.ser.read(n)
            i = buf.find(CMD_HEADER)
            if i < 0 or len(buf) < i + 6:
                continue
            (length,) = struct.unpack_from('<H', buf, i + 4)
            if len(buf) < i + 6 + length + 4:
                continue
            ack, status = struct.unpack_from('<2H', buf, i + 6)
            if ack != word | 0x0100:
                del buf[:i + 1]
                continue
            if status != 0:
                raise RadarError(f'command 0x{word:04X} failed (status {status})')
            return bytes(buf[i + 10:i + 6 + length])
        raise RadarError(f'no reply to command 0x{word:04X}. Is the radar RX wired to the adapter TX?')

    @contextlib.contextmanager
    def config_mode(self):
        """Commands only work in config mode, and the radar stops streaming targets
        while it's in it. The radar sometimes ignores the first 'enable config'
        while it's busy streaming, so that one is retried."""
        try:
            for attempt in range(4):
                try:
                    self.command(CMD_ENABLE_CONFIG, b'\x01\x00', timeout=0.4)
                    break
                except RadarError:
                    if attempt == 3:
                        raise
                    time.sleep(0.1)
            try:
                yield
            finally:
                self.command(CMD_END_CONFIG)
        finally:
            self.reader = FrameReader()  # drop anything half-read

    def _mode(self):
        (mode,) = struct.unpack_from('<H', self.command(CMD_QUERY_MODE))
        return {1: 'single', 2: 'multi'}.get(mode, f'unknown ({mode})')

    def _version(self):
        v = self.command(CMD_VERSION)[2:8]  # e.g. V2.02.23090617
        return f'V{v[1]}.{v[0]:02X}.{int.from_bytes(v[2:6], "little"):08X}' if len(v) == 6 else '?'

    def setup(self, multi=True, attempts=3):
        """Put the radar in a known state: up to 3 targets (or 1), zone filter off.
        Call once after opening; it checks the result and retries. Returns a dict
        with the firmware version, the tracking mode, and any zone filter it removed."""
        want = 'multi' if multi else 'single'
        for attempt in range(attempts):
            try:
                with self.config_mode():
                    info = {'firmware': self._version()}
                    self.command(CMD_MULTI_TARGET if multi else CMD_SINGLE_TARGET)
                    info['mode'] = self._mode()
                    zone = self.command(CMD_QUERY_ZONE)
                    ztype = struct.unpack_from('<H', zone)[0] if len(zone) >= 2 else 0
                    if ztype != 0:  # a zone filter hides people in (or outside) its boxes
                        self.command(CMD_SET_ZONE, bytes(26))
                        info['zones_removed'] = ZONE_TYPES.get(ztype, str(ztype))
                if info['mode'] != want:
                    raise RadarError(f'asked for {want}-target tracking, radar says {info["mode"]}')
                self.info = info
                return info
            except RadarError:
                if attempt == attempts - 1:
                    raise
                time.sleep(0.3)

    def set_mode(self, multi=True):
        """Multi-target (up to 3) or single-target tracking."""
        with self.config_mode():
            self.command(CMD_MULTI_TARGET if multi else CMD_SINGLE_TARGET)

    def get_mode(self):
        """'multi' or 'single': how many targets the radar is set to track."""
        with self.config_mode():
            return self._mode()

    def close(self):
        self.ser.close()


def format_frame(targets, hz):
    slots = {t.slot: t for t in targets}
    parts = [f'{hz:4.1f} Hz']
    for s in (1, 2, 3):
        t = slots.get(s)
        parts.append(f'T{s} {t.distance:5.2f} m {t.angle:+4.0f}° {t.speed:+5.2f} m/s' if t
                     else f'T{s}  --{" " * 22}')
    return ' | '.join(parts)


def describe_setup(radar, multi=True):
    """Run radar.setup() and return one line saying how it went (never raises RadarError)."""
    try:
        info = radar.setup(multi=multi)
    except RadarError as e:
        return f'warning: radar setup failed, it keeps its old settings: {e}'
    line = f'radar firmware {info["firmware"]}, tracking up to {3 if multi else 1} target(s)'
    if 'zones_removed' in info:
        line += f'; removed a zone filter ("{info["zones_removed"]}") that was hiding targets'
    return line


def _no_data_hint(radar):
    if radar.bytes_in == 0:
        return ('no bytes from the radar. Check: radar TX -> adapter RX, 5V and GND, '
                'and that this is the right port.')
    return (f'{radar.bytes_in} bytes but no valid frames. Wrong baud or a loose wire; '
            'run with --raw and look for "aa ff 03 00 ... 55 cc".')


def main():
    ap = argparse.ArgumentParser(description='Print HLK-LD2450 radar targets.')
    ap.add_argument('port', nargs='?', help='serial port (default: find the USB-UART adapter)')
    ap.add_argument('--raw', action='store_true', help='hex dump the incoming bytes instead')
    ap.add_argument('--single', action='store_true', help='track 1 person instead of up to 3')
    ap.add_argument('--multi', action='store_true', help=argparse.SUPPRESS)  # the default now
    args = ap.parse_args()

    import serial
    try:
        radar = LD2450(args.port)
    except (RadarError, serial.SerialException) as e:
        sys.exit(f'error: {e}')
    print(f'reading {radar.port} at {BAUD} baud. Ctrl+C to stop.', file=sys.stderr)

    try:
        if args.raw:  # no setup: this is for checking wiring
            while True:
                data = radar.ser.read(30)
                if data:
                    print(data.hex(' '))
            return
        print(describe_setup(radar, multi=not args.single), file=sys.stderr)

        tty = sys.stdout.isatty()
        rate = Rate()
        last = time.monotonic()
        warned = False
        while True:
            frames = radar.poll()
            now = time.monotonic()
            for targets in frames:
                rate.tick(now)
                line = format_frame(targets, rate.hz)
                print(f'\r{line}\x1b[K' if tty else line, end='' if tty else '\n', flush=True)
                last, warned = now, False
            if now - last > 3 and not warned:
                print(f'\n{_no_data_hint(radar)}', file=sys.stderr)
                warned = True
    except KeyboardInterrupt:
        print()
    finally:
        radar.close()


if __name__ == '__main__':
    main()
