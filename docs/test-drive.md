# Test drive: trying the new version on the rover

About 30-45 min. Laptop and Pi on the same Wi-Fi (skynet, or your hotspot "22").
Nobody should run the old setup (`~/lidar_rover`, `~/rover_gui`, `camera_stream_ros.py`) at the same
time: both use the same Arduino, LiDAR and camera. `run.sh` refuses to start if the old one is running.

## 0. Start (one terminal, one command)

```bash
ssh lidarrover@lidarrover.local
~/rover_trial/run.sh
```
Wait ~20 s (Nav2 comes up at ~10-15 s). Then on the laptop or phone browser: `http://lidarrover.local:8080`
(or `http://<pi-ip>:8080`; `hostname -I` on the Pi shows it). Ctrl-C in the terminal stops everything.

Options go on the end: `~/rover_trial/run.sh vision_guard:=true`, `... dry_run:=true`, `... --show-args`.

Check in the GUI: top-left pill says **connected**, the map draws, the rover is drawn to scale.

### Extras, and terminals

- **Camera (C922):** nothing to do; plugged into the Pi and `run.sh` starts it (`camera:=none` to skip).
- **PS5:** already paired and trusted on the Pi. Press the **PS button** and it connects by itself
  (light bar goes solid). Do it before or after `run.sh`, either works. USB cable works too.
- **Radar:** plug it in, then `~/rover_trial/run.sh radar:=true`.
- **Terminals:** `run.sh` fills its terminal with logs. You don't need to type anything there: the GUI
  does the driving, modes, explore, maps. For extra commands, open a second `ssh` window.
  Better: run it inside tmux, so it survives Wi-Fi drops and frees the window:
  ```bash
  tmux new -s rover          # then: ~/rover_trial/run.sh
  # Ctrl-b then d  -> detach (keeps running);  tmux attach -t rover  -> back to the logs
  # stop: attach, then Ctrl-c
  ```
  Without tmux, if the SSH connection drops, the stack stops and the rover stops (safe, but you restart).

## 1. Bench check, wheels OFF the ground (nothing can hit anything)

1. Clear ~1 m in front and around the rover.
2. **GUI stick** (manual mode): push forward a little. Wheels should spin; the velocity readout moves.
3. **PS5**: same. Then wiggle the GUI stick and the PS5 together: whichever you move drives, no stutter.
4. **Stop button**: tap while driving → wheels stop, button turns to "resume", the stick does nothing.
   Hold resume → drives again.
5. **Auto-stop**: hold a box ~30 cm in front of the bumper, at LiDAR height (~18 cm / 7 in up). Push the
   stick forward → wheels should NOT spin and the GUI shows "obstacle: stopped". Pull back → they
   spin (it never blocks moving away). Same with the box behind the rover when reversing.
6. If the rover refuses to move forward with **nothing** in front: the LiDAR sees part of the rover.
   Stop the stack, run `bash ~/rover_trial/bench/scan_dump.sh`, and send me the output.

## 2. Camera + YOLO

1. Camera button (or `C`): boxed video from the C922; the line under it says what it sees + fps
   (should be ~10, it's capped there to leave CPU for driving).
2. Walk in front: "**person**" appears. Walk away slowly and note the distance where it drops out
   (the old setup at 256 px for comparison, if you want).
3. System stats (`I`): CPU and SoC temp with everything running. Above ~80 °C, tell me.

## 3. On the floor, slowly

1. Manual, drive around the room with the GUI: the map should turn so the rover always points up
   (settings → "turn the map with the rover" if you want it off). Up on the stick = forward.
2. **Auto-stop for real**: drive slowly at a wall or a person's legs → stops ~15-20 cm short, can
   back away. Try a low box (< 18 cm): the LiDAR can't see it, so it WILL hit it. That's the gap the
   ultrasonics fill later. Don't use anything fragile.
3. **Auto + goal**: `set goal` (G), tap a spot behind a box. It should plan around it. Step in front of it
   on the way: it slows/stops, then continues when you move.
4. **Stop in auto**: send a goal, tap stop mid-way → stops right away, switches to manual, goal cancelled.
5. **Auto-map** (E, was "explore"): the rover drives itself to the edges of what it has not mapped yet, one after another, until the room is mapped. Press again (or stop) to end it.

## 4. Maps

1. After driving around: maps (`P`) → name `test1` → save.
2. Ctrl-C, `~/rover_trial/run.sh` again: blank map. Load `test1` without moving the rover → the map
   lines up around it.
3. Move the rover, restart, load → it's in the wrong spot → maps → "set rover position", press where it
   is, drag the way it faces → lines up. Then send a goal across the room.

## 5. Compare with the old setup (to decide whether to keep it)

Ctrl-C the trial, start the team's setup the usual way, repeat 1.5 / 3.2 / 3.4. Note what differs.

## Write down

- Anything that didn't do what this page says (what you did, what happened).
- Person detection distance, camera fps, SoC temp.
- How far from obstacles it stopped (too close / too far → one number to tune).
