# Radar (HLK-LD2450) on the map: to finish

Code is done: `scripts/radar_node.py` (uses `radar/ld2450.py` unchanged), launch option `radar:=true`,
orange dots + a "radar: N people" chip in the GUI. Off by default, so nobody without the radar notices it.

## Decisions taken

- **Radar → Pi, over its USB-serial adapter** (256000 baud). The driver already exists in Python; the
  Due would need a new serial protocol and buys nothing.
- **Dots only while the rover stands still** (speed under 2 cm/s and 0.03 rad/s for 1 s). The radar
  reports moving targets; when the rover moves, everything moves relative to it. The chip says
  "radar: paused while moving". Raw tracks are always on `/radar/targets` (radar frame) for debugging.
- **Mount:** front edge, 13 in (0.33 m) ahead of the LiDAR, facing forward. Long edge vertical,
  antenna side out (see `radar/ld2450.py` header). Height in the launch: `radar_z:=0.25` (change it).
  Facing backward as a sentry: `radar_yaw:=3.1416`.

## Steps

1. Mount it rigidly (long edge vertical). Keep the LiDAR's spinning head out of its back lobe.
2. Plug the adapter into the Pi. Check: `ls -l /dev/serial/by-id/`.
   - If the radar's adapter is **also a CP2102 with serial 0001** (same as the LiDAR's), the by-id
     names collide. Then use the by-path names instead (`ls -l /dev/serial/by-path/`) for both:
     `run.sh lidar_port:=/dev/serial/by-path/... radar_port:=/dev/serial/by-path/...`
   - Otherwise `radar_port:=auto` finds it (the one adapter that isn't the LiDAR).
3. `~/rover_trial/run.sh radar:=true`, then `ros2 topic echo /radar/status`: `connected: true`, `hz` ≈ 10.
4. Park the rover, walk in front of it: dots should follow you on the map.
   - Dots on the wrong side when you step left/right → `radar_flip_x:=true`.
   - Dots offset forward/back → fix `RADAR_X` / `radar_z` in `full_rover.launch.py`.
5. Optional: the desktop viewer still works on the laptop: `uv run radar/radar_view.py`.

## Ideas for later

- Feed radar people into Nav2's costmap (only while parked) so a goal plans around them.
- Sentry mode: rover parked, radar facing a doorway, GUI toast + headlights ON when someone enters.

## Same adapter as the LiDAR (found 11/11)

The radar's USB-serial adapter is a CP2102 with serial number "0001", exactly like the LiDAR's, so
`/dev/serial/by-id/` has one name for both and points it at whichever was plugged in last (once it
pointed at the radar, which would have broken the LiDAR). `run.sh` now asks each adapter for an
RPLidar health reply (`pi/find_lidar.py`) and passes the one that answers as `lidar_port`; the radar
node then takes the other adapter. Override with `lidar_port:=/dev/...` / `radar_port:=/dev/...`.

If the radar node says it gets no data: the adapter is fine but the board isn't talking. Check its 4
wires: 5V, GND, adapter TX -> radar RX, adapter RX -> radar TX (crossed). Quick test with nothing
running: `python3 ~/rover_trial/LidarRover/radar/ld2450.py /dev/ttyUSBx` should print targets.

## 11/12: false dots, and "the radar stops the rover"

The radar can't stop the rover: nothing in the drive chain reads it. Dots only show after the rover
has stood still, so a dot appears *because* it stopped, not the other way round. What does stop a
rover that "isn't stuck": the radar's **bracket or cable in the LiDAR's slice** (see wiring.md). That
is now filtered out of the scan (`scan_filter_node`, [autoheal.md](autoheal.md)).

A dot now needs: 5 radar frames in a row, rover still for 1.5 s, 0.4-6 m away, and LiDAR points
within 0.5 m of it. Dropped ones are counted (`ghosts` on `/radar/status`, tooltip of the radar chip).
`ros2 param set /radar_node lidar_check false` shows unconfirmed ones again.
