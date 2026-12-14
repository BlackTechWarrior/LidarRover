# Wiring the radar, ultrasonics and battery sense

What goes where, what powers what, and how to check each one. The code for all three is already in
the trial; each is switched on with a `run.sh` option, so nothing breaks before it's wired.

## Who powers what

```
6S LiPo (22.2 V nominal, 25.2 V full) ──> motor driver / main power ──> Pi 5 (via its 5 V supply)
                                                                  │
   Pi 5 USB ports ── LiDAR (CP2102)          Arduino Due  <── USB from the Pi (powers the Due)
                ├── Logitech C922              ├── 5V pin  ──> HC-SR04 VCC (15 mA each)
                ├── Arduino Due                ├── GND     ──> HC-SR04 GND, battery − (common ground)
                └── radar's USB-serial adapter ├── D22..D25 ─> HC-SR04 TRIG / ECHO (ECHO through a divider!)
                     (powers the radar, 5 V)   └── A1      <── battery divider (100k / 12k)
```

- **The Due's pins are 3.3 V and NOT 5 V tolerant.** Anything 5 V going *into* a Due pin needs a
  divider: the HC-SR04 ECHO line and the battery sense. 3.3 V going *out* (TRIG) is fine.
- **Common ground:** battery −, Due GND and the Pi's GND must be the same ground. They already are if
  the Due and motor driver are working together; just don't add a separate ground.
- Before wiring, check the main Due sketch doesn't already use D22-D25 or A1 (it isn't in any repo:
  please add it to `firmware/`). Change the pin numbers in `firmware/battery_ultrasonic.h` if needed.

## 1. Radar (HLK-LD2450) → Pi, over a USB-serial adapter

**Parts:** the LD2450, the USB-serial adapter you used on the laptop (CP2102 / CH340 / FTDI), 4 short
wires (the radar's 4-pin connector cable), a bracket.

| LD2450 pin | to adapter | note |
|---|---|---|
| 5V | 5V (VCC) | the adapter's 5 V comes from the Pi's USB: plenty for the radar |
| GND | GND | |
| TX | RX | crossed: radar transmits, adapter receives |
| RX | TX | |

If the adapter has a 3.3 V / 5 V logic jumper, set it to **3.3 V** (the radar's serial lines are 3.3 V).

**Mounting:** front of the rover, facing forward, **long edge vertical**, antenna side out (the end with
the 2x2 patch group up). Rigid: no wobble.

**IMPORTANT, the LiDAR plane:** the LiDAR scans a flat slice ~18 cm (7 in) off the floor. If the radar or
its bracket sticks into that slice anywhere inside the rover's outline, the LiDAR sees it as an obstacle
*inside the rover*, and the safety check will refuse to move in any direction. Keep the radar and bracket
entirely **below** or entirely **above** that slice. Also keep the spinning LiDAR out of the space
right behind the radar (its back picks up motion; a small metal plate behind it helps).

**Check:**
1. Plug the adapter into a free Pi USB port. `ls -l /dev/serial/by-id/` should show a second device.
   If it's *also* "Silicon_Labs_CP2102 ... 0001" (same as the LiDAR's), tell me: the names collide
   and I'll switch both to USB-port-based names.
2. With the stack stopped: `bash ~/rover_trial/bench/scan_dump.sh`: nothing may be "INSIDE footprint".
3. `~/rover_trial/run.sh radar:=true`. The GUI shows a "radar: …" chip. Park the rover and walk
   in front: orange dots follow you. Dots on the wrong side → add `radar_flip_x:=true`.
   Wrong height in the launch file → `radar_z:=<metres>`.

## 2. Ultrasonics (2x HC-SR04) → Due

Your rover has a mount in the middle of the front, with two slots angled toward the front wheels.

### Plan 2 (recommended): both sensors in that mount, one aimed toward each front wheel's path

Covers the area just ahead of each front wheel (where chair legs got clipped). Leaves a narrow strip
dead centre uncovered: the LiDAR covers it above 18 cm; only a *low* thing exactly centred is missed.

- Make sure the beams point **ahead of** the wheels, not *at* the tyres: a sensor that sees its own
  tyre reads ~20-30 cm forever, and the rover will refuse to drive forward.
- Measure the angle each one points out from straight ahead (default assumed: **30°**).
- Mount height ~6-10 cm, tilted up 3-5° so they don't echo off the floor.

### Plan 1: one sensor in the middle, pointing straight ahead

Simpler; covers a 10-15 cm wide strip down the middle only. It would *not* have caught the chair legs at
the wheels. Use it only if the angled mount doesn't work out.

### Wiring (each sensor)

```
HC-SR04 VCC  ── Due 5V
HC-SR04 GND  ── Due GND
HC-SR04 TRIG ── Due D22 (left / only one)      D24 (right)
HC-SR04 ECHO ──[1 kΩ]──┬── Due D23 (left)        D25 (right)
                       └──[1.8 kΩ]── GND          5 V echo -> 3.2 V. REQUIRED, or it damages the Due.
```

### Arduino sketch

In the main Due sketch:
```cpp
#define US_COUNT 2            // Plan 2; use 1 for Plan 1
#include "battery_ultrasonic.h"
// setup():  battery_setup();  ultrasonic_setup();
// loop():   battery_update(); ultrasonic_update();
```
Serial monitor: lines like `u 87 143` (cm; `-1` = nothing in range), about 8 a second.
With nothing in front, both should read -1 or well over 100. A steady 20-40 means a sensor sees a tyre
or the floor: re-aim it.

### Start the rover with them

```bash
~/rover_trial/run.sh ultrasonic:=two ultrasonic_yaw_deg:=30      # Plan 2, with your measured angle
~/rover_trial/run.sh ultrasonic:=center ultrasonic_names:=center,-   # Plan 1
```
Check: `ros2 topic echo /ultrasonic/left` (or `/ultrasonic/center`). Then a shoebox (lower than 18 cm)
in front of a wheel, drive at it slowly: it should stop. Without `ultrasonic:=...` the rover ignores them.

## 3. Battery voltage → Due A1

See [battery.md](battery.md) for the full reasoning. Wiring:

```
battery + ──[100 kΩ]──┬── Due A1          put the 100 kΩ right at the battery end, so a damaged wire
                      ├──[12 kΩ]── GND     carries only a fraction of a milliamp, never battery current
                      └──[100 nF]── GND
battery − ── Due GND (common ground)
```
Tap battery + where it's already broken out: the motor driver's input screw terminal, or a pigtail off
the main XT60 / power distribution. **Measure A1 with a multimeter before connecting it to the Due:
about 2.7 V with a full pack, never above 3.3 V.**

Start with `~/rover_trial/run.sh` (run.sh already passes the 6S range); the GUI shows "24.6 V · 86%".

## Shopping list

- 2x 1 kΩ, 2x 1.8 kΩ (ultrasonic echo dividers)
- 1x 100 kΩ, 1x 12 kΩ, 1x 100 nF (battery divider); 1 % resistors if you have them
- jumper wires (female-female for the HC-SR04 / radar headers), heat-shrink
- the USB-serial adapter for the radar (you have one), a bracket / standoffs
