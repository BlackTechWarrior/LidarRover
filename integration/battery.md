# Battery voltage on the GUI: to finish

Pi side and GUI are done: the Due sends `b <volts>`, `rover_master_node` publishes
`/rover/battery` (sensor_msgs/BatteryState), the GUI shows a "12.4 V · 72%" chip in the top bar
(hidden until the first reading). Arduino code: `firmware/battery_ultrasonic.h`.

## Battery

**6S LiPo (Multistar), 22.2 V nominal.** 4.2 V/cell full = 25.2 V; 3.3 V/cell under load = 19.8 V
(treat as empty); 3.0 V/cell = 18.0 V is damage territory. `run.sh` passes
`battery_empty_v:=19.8 battery_full_v:=25.2`, so the GUI shows volts and %: yellow under 30 %
(~21.4 V), red under 15 % (~20.6 V, ~3.4 V/cell): stop and charge. Voltage sags while the motors
pull, so read it when the rover is still.

## Wiring (Due is 3.3 V: never more than 3.3 V on a pin)

```
battery + ──[ 100 kΩ ]──┬── A1 (Due)
                        │
                     [ 12 kΩ ]   100 nF from A1 to GND (noise)
                        │
battery − ──────────────┴── GND (Due)
```
A1 sees battery × 12/112: full 6S (25.2 V) → 2.70 V; it would take 30.8 V to reach 3.3 V.
Use 1 % resistors. **Do not use 47k/10k** (an earlier draft): with 6S it puts ~4.4 V on the pin.
Battery − must be the same ground as the Due (it already is if the motor driver and Due share ground).
Put it on the battery side of the main switch, or it reads 0 when off (that's fine too).

## Steps

1. Build the divider; with a multimeter, check A1 is about 2.7 V (under 3.3 V) with the battery full, BEFORE connecting it to the Due.
2. In the main Due sketch: `#include "battery_ultrasonic.h"`, `battery_setup()` in setup(),
   `battery_update()` in loop(). (Pin A1 is a suggestion; change `BATTERY_PIN` if it's used.)
3. Arduino serial monitor: `b 12.43` lines twice a second.
4. Calibrate: battery voltage by multimeter ÷ the `b` value → `BATTERY_CAL`.
5. On the rover: `ros2 topic echo /rover/battery`, then the GUI chip.

The main sketch isn't in any repo yet: please add it to `firmware/` so changes can be reviewed.
