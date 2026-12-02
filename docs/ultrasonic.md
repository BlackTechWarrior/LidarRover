# Two HC-SR04 ultrasonics: to finish

## Why

The LiDAR scans one flat slice 18 cm off the floor. Anything lower (a box, a step, a bag) is
invisible to it, and YOLO only knows the classes it was trained on and can't tell distance. Two
ultrasonics low on the front corners cover that blind zone, and they feed the same safety check
(collision_monitor) as the LiDAR, so the rover stops for them in manual and auto.

## Decisions taken

- **Ultrasonics → Arduino Due** (they need microsecond echo timing; the Pi's Linux can't do that
  reliably). The Due sends `u <left cm> <right cm>`; `rover_master_node` publishes
  `/ultrasonic/left` and `/ultrasonic/right` (sensor_msgs/Range).
- **Opt-in:** `ultrasonic:=true` adds them to collision_monitor. Off by default, because a sensor that
  is listed but silent makes collision_monitor stop the rover.
- Placement: the rover's front-centre mount, two sensors angled toward the front wheels' paths
  (`ultrasonic:=two ultrasonic_yaw_deg:=<angle>`), or one straight ahead (`ultrasonic:=center`).
  Full wiring and steps: [wiring.md](wiring_schematic.png).

## Wiring (each sensor; the Due is 3.3 V)

```
HC-SR04 VCC ── 5V (Due)          HC-SR04 GND ── GND
HC-SR04 TRIG ── D22 (left) / D24 (right)     3.3 V trigger works
HC-SR04 ECHO ──[ 1 kΩ ]──┬── D23 (left) / D25 (right)
                         └─[ 1.8 kΩ ]── GND             5 V echo -> 3.2 V. REQUIRED.
```

## Steps

1. Mount low on the front corners, pointing forward and slightly out, clear of the bumper/wheels.
2. Wire as above (dividers on ECHO!). Pins are suggestions: check the main sketch first.
3. Main Due sketch: `#include "battery_ultrasonic.h"`, `ultrasonic_setup()`, `ultrasonic_update()`.
   It's non-blocking (pin interrupts), fires one sensor at a time 60 ms apart.
4. Serial monitor: `u 87 143` lines; `-1` means no echo.
5. On the rover: `~/rover_trial/run.sh ultrasonic:=true`; `ros2 topic echo /ultrasonic/left`.
6. Put a shoebox (lower than 18 cm) in front, drive at it in manual: it should stop.

If the floor itself echoes (ranges jumping to ~20-40 cm on open floor), tilt them up a few degrees.
