# Arduino Due firmware

The Due sits between the Raspberry Pi and the two Sabertooth 2×25 motor drivers. It talks to the
Pi over USB serial at 115200 baud (`/dev/ttyACM0`) using short text lines:

| Direction | Line | Meaning |
|---|---|---|
| Pi → Due | `v <linear_x> <angular_z>` | drive command (m/s, rad/s), sent at 20 Hz. The Due stops the motors if none arrives for 500 ms |
| Pi → Due | `c <0\|1\|2>` | drive mode for the LED strips: red in manual, blue in autonomous |
| Due → Pi | `e <left_ticks> <right_ticks>` | encoder counts for odometry |
| Pi → Due | `l <0\|1\|2>` | headlights off / on / auto (`headlights.h`, optional, not fitted) |
| Due → Pi | `b <volts>` | battery voltage (`battery_ultrasonic.h`, optional, not fitted) |

## Files

- `rover_due/rover_due.ino`: the drive sketch. Sabertooths on `Serial1` (TX1 = pin 18) in packetized
  serial at 9600 baud (front driver address 130, rear 128), encoders on D2/D4 (front-left),
  D3/D5 (front-right), D21/D6 (rear-left), D20/D7 (rear-right), 90 ticks per wheel revolution,
  0.127 m wheel radius, 0.47 m wheel base. It handles the `v` and `e` lines.
  **Note:** the copy flashed on the rover for Demo Day also drives the LED strips from the `c` line.
  That version was flashed from a teammate's laptop and is not in this repository. Add the LED
  strip output (see `docs/wiring_schematic.png`) if you are reflashing from this copy.
- `headlights.h`, `battery_ultrasonic.h`: drop-in headers for headlights, battery voltage sensing and
  two HC-SR04 ultrasonic sensors. The ROS side supports them (`ultrasonic:=two`, battery chip in the
  GUI), but the hardware was **not installed** on the final rover. Instructions are at the top of each file.

## Flashing

1. Install the Arduino IDE (or `arduino-cli`), add the **Arduino SAM Boards (32-bit ARM Cortex-M3)**
   core, and install the **Sabertooth** library (Dimension Engineering, "Sabertooth Arduino Libraries").
2. Open `rover_due/rover_due.ino`, pick board **Arduino Due (Programming Port)**, plug the Due's
   programming port into the computer, upload.
3. Plug the programming port into the Pi. It shows up as `/dev/ttyACM0`.
