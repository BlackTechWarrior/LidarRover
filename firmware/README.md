# Arduino Mega firmware

**The rover's main sketch is not in this repo yet.** The Mega runs firmware that
speaks `rover_master_node.py`'s serial protocol, and the only copy is on the
laptop that last flashed it. Add it here (`firmware/rover_mega/rover_mega.ino`)
so the Mega can be reflashed without that laptop.

What it has to do, from `rover_master_node.py` (115200 baud, `/dev/ttyACM0`):

| Direction | Line | Meaning |
|---|---|---|
| computer → Mega | `v <linear_x> <angular_z>` | drive command, 20 Hz; stop if none for a while |
| computer → Mega | `c <0\|1\|2>` | status LED: manual / Nav2 / exploring |
| computer → Mega | `l <0\|1\|2>` | headlights off / on / auto (`headlights.h`) |
| Mega → computer | `e <left_ticks> <right_ticks>` | encoder counts for odometry |
| Mega → computer | `h <on 0\|1> <ldr>` | headlight state, twice a second (`headlights.h`) |

The closest copy found so far is `MavSentry/low_level_firmware/packetized.ino`
(Sabertooths on `Serial1`, `v` in and `e` out). It has no `c` or `l`, so it is
older than what's on the Mega.

`headlights.h` drops into the main sketch with three lines; see the top of the file.
