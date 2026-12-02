#!/usr/bin/env python3
"""Print the serial port the RPLidar is on, or nothing if none answers.

The LiDAR and the LD2450 radar both use CP2102 adapters with the same serial number ("0001"), so
/dev/serial/by-id has ONE name for the two and points it at whichever was plugged in last, and
ttyUSB0/1 swap with plug order. So ask each USB-serial adapter for an RPLidar health report
(A5 52 -> reply starts A5 5A); the radar ignores those bytes. Prints a /dev/serial/by-path name,
which stays the same for the whole run. Used by run.sh before the stack starts (ports must be free).
"""
import os
import sys
import time

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    sys.exit(0)

BAUD = int(sys.argv[1]) if len(sys.argv) > 1 else 115200
ADAPTERS = {(0x10C4, 0xEA60), (0x1A86, 0x7523), (0x0403, 0x6001)}  # CP210x, CH340, FTDI


def by_path(dev):
    d = '/dev/serial/by-path'
    try:
        for name in sorted(os.listdir(d)):
            if os.path.realpath(os.path.join(d, name)) == os.path.realpath(dev):
                return os.path.join(d, name)
    except OSError:
        pass
    return dev


def is_rplidar(dev):
    try:
        with serial.Serial(dev, BAUD, timeout=0.4) as s:
            s.dtr = False
            time.sleep(0.05)
            s.reset_input_buffer()
            s.write(b'\xa5\x52')
            return s.read(7).startswith(b'\xa5\x5a')
    except (OSError, serial.SerialException):
        return False


for p in list_ports.comports():
    if (p.vid, p.pid) in ADAPTERS and is_rplidar(p.device):
        print(by_path(p.device))
        break
