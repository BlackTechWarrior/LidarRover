# Safety chain: one obstacle check for every way the rover is driven

## What was wrong (original code)

- Only Nav2's own commands went through `collision_monitor`. Driving with the PS5 or the web GUI
  went straight from `/joy` to the Arduino, so **manual driving never stopped for anything**.
- The YOLO "vision guard" was **off by default**, only reacted to `person`, and only in auto mode.
- The old GUI's E-STOP published `/rover/estop`, which **nothing subscribed to**. In auto mode the
  rover kept driving.
- Nav2's footprint was 0.50 x 0.40 m; the rover is 0.66 x 0.584 m (26 x 23 in), so Nav2 thought it
  fit through gaps it doesn't and let the wheels clip things.
- The PS5 (`joy_node`, 20 Hz zeros while idle) and the GUI both published `/joy` and shared one
  button-edge memory: the two fought, and the GUI's mode label could disagree with the rover.

## How it works now

```
PS5 /joy ───────────────> rover_master_node ─> /cmd_vel_joy ─┐ priority 100
web GUI /rover/joy_gui ─> rover_master_node ─> /cmd_vel_gui ─┤ priority 90
Nav2 controller -> velocity_smoother ─> /cmd_vel_smoothed ───┤ priority 10
                                                         twist_mux ─> /cmd_vel_mux
          locks: /rover/lock/estop (255, blocks all), /rover/lock/manual (50, blocks Nav2)
                         Nav2 collision_monitor ─> /cmd_vel_safe ─> rover_master_node ─> Due 'v'
```

- `collision_monitor` uses the footprint in **approach** mode: it simulates the commanded motion and
  slows it so the footprint never gets within ~1.2 s of an obstacle (`time_before_collision`).
  Moving *away* (reversing, turning away) is never limited, so a blocked rover can get itself out.
  That is the "stop and wait until the obstacle moves" behaviour: push the stick at a wall and it
  stops; when the obstacle leaves, the same stick drives again.
- With a Nav2 goal, the costmaps (now with the real footprint) make Nav2 replan around the obstacle;
  collision_monitor is the last line if something jumps in.
- If anything in the chain dies (no `/cmd_vel_safe` for 0.5 s) the master node sends zero.
- Only a stick that is *moving* is forwarded (plus one zero on release), so an idle PS5 never locks
  out the GUI. Whichever stick moves drives.
- Mode switching: PS5 X still toggles; the GUI uses `/rover/set_mode` (`manual` / `auto` / `toggle`).
  The rover's real mode is on `/rover/mode`.
- Stop: `/rover/stop` (Empty; the new GUI) or `/rover/estop` (Bool true; the old GUI) latch a stop,
  turn exploration off, cancel Nav2 goals and switch to manual. `/rover/resume` releases it.
  Optional PS5 stop button: parameter `estop_button` (default off).
- `/rover/safety` (JSON, 5 Hz) tells the GUI: `estop`, `blocked`, `slowed`, `chain_ok`. The GUI shows
  "obstacle: stopped / slowing" chips.

## Bench test results (11/11, `run.sh dry_run:=true`, nothing sent to the motors)

- GUI stick → twist_mux: works (0.5 stick → 0.40 m/s on `/cmd_vel_mux`).
- Stop latches: with the stop on, nothing passes twist_mux; resume releases it.
- collision_monitor active; it **blocked forward driving with StopZone**, because the LiDAR sees
  something 0.38-0.45 m straight ahead (from -10° to +40°), i.e. 5-12 cm past the front edge.
  **Resolved:** that was something on the bench in front of the rover, not the rover: a second scan
  with the area cleared shows the front open (2.5-8 m) and no returns inside the footprint. So the
  stop was correct and no self-filter is needed.
- Run it yourself: `~/rover_trial/run.sh dry_run:=true`, then `python3 ~/rover_trial/bench/chain_test.py`
  (and `bash ~/rover_trial/bench/scan_dump.sh` with the stack stopped, to see what's around the LiDAR).

## To test (on the rover, wheels off the ground first)

1. `~/rover_trial/run.sh`, open `http://<pi>:8080`.
2. Manual, drive slowly at a wall with the PS5: it should slow and stop ~0.3-0.5 m before it, and
   the GUI should show "obstacle: stopped". Reverse: should move freely.
3. Same with the GUI stick. Then wiggle both: whichever moves drives, no stutter.
4. Auto + goal behind a box: Nav2 should go around. Walk in front of it: it should stop, then go on.
5. Press stop in auto: the rover must stop immediately and switch to manual; hold to resume.
6. `ros2 topic echo /collision_monitor_state` while doing 2 shows what collision_monitor decided.

## Turning, thin legs, low things

- Turning (on the spot or while driving) is checked by FootprintApproach: the whole outline is swept
  along the commanded motion for 1.2 s, so a corner swinging into something front or back is stopped.
  The StopZone strip only applies to straight forward/backward driving.
- Both need a minimum number of LiDAR points in the danger area. Lowered to 3 (was 6 / 4) on 11/11
  because a thin chair/table leg only returns 3-5 points at ~0.5 m and was being ignored.
- Anything lower than the LiDAR's 18 cm slice is invisible (shoes, boxes, chair bases): ultrasonics.

## Fixed 11/11: stuck, wouldn't reverse after stopping

The approach check let the rover creep until an obstacle touched its (padded) outline; once a point
is inside that outline, collision_monitor blocks every direction, so reverse didn't work until the
obstacle cleared. Now the approach outline is 2-1 cm *inside* the chassis and the stop strips are the
full width (±0.33 m, wheels included), so the strip stops it ~17 cm out and reversing always works.

## Margins and getting unstuck (11/11, after the first drives)

| what | value | why |
|---|---|---|
| Stop strips (front / back) | ±0.38 m wide, 0.34-0.55 m out | wheels + 5 cm each side; stops ~21 cm short |
| Approach outline (turns) | 3 cm inside the chassis, 0.60 x 0.524 m | outward margin re-creates "can't reverse"; exactly the chassis also trapped it once it touched something (LiDAR noise puts points on the edge) |
| Auto recoveries (back up, spin) | no costmap pre-check (`simulate_ahead_time: 0`) | collision_monitor alone decides, as in manual; the costmap check refused to back away from something touching the padded outline |
| Costmap padding (auto paths) | 5 cm (was 3; 8 was too much) | 8 cm closed off gaps and even the rover's own spot, so planning failed |
| Stuck detection | no 10 cm or 20° progress in 8 s (was 15 cm / 15 s, distance only) | turning to face a re-route now counts as progress |
| Recovery (auto) | back up 20 cm, re-plan; again; wait 2 s; again; spin 90°; up to 12 tries | backs up only as far as needed to find a way on; at 0.25 m/s (0.15 didn't move the skid-steer) (`config/navigate_backup_first.xml`) |
| Recovery turns | after a 20 cm step back: turn ~30° left, then ~30° right (a blocked turn fails fast) | points the nose away from the obstacle so a route opens up |
| Goal outcome | GUI toast + red chip "goal can't be reached" when Nav2 gives up; toast "goal reached" | `/rover/nav_event`, from Nav2's goal status (quiet while exploring) |
| Route choice | Dijkstra (NavFn) on distance + obstacle penalty; penalty 0.55 m / 4.5 (was 0.7 m / 3.0) | the wide penalty made it take long detours |

Limit: the rover has no bump sensor. If it pushes on something the LiDAR can't see and the wheels
slip, the encoders still count, so it "thinks" it's moving and stuck detection takes longer. The
ultrasonics (low, front corners) are the real fix for low or thin things.

## Tuning

- Stops too early / too late: `collision_monitor.FootprintApproach.time_before_collision` in
  `config/nav2_params.yaml` (1.2 s now; at 0.8 m/s that's ~1 m of warning).
- If the LiDAR sees part of the rover itself (camera mast, radar mount), collision_monitor will think
  it is always about to hit something and refuse to move. Check with `ros2 topic echo /scan` for
  ranges < 0.4 m while nothing is near; fix by moving the part or adding a laser filter.

## Footprint

`[[0.33, 0.292], [0.33, -0.292], [-0.33, -0.292], [-0.33, 0.292]]` plus 3 cm padding, in both
costmaps. Local costmap is now 4 x 4 m (was 3 x 3, small for a 0.66 m rover); its inflation radius is
0.50 m (just past the 0.44 m corner radius).

## Drive sources

| topic | from | priority |
|---|---|---|
| `/cmd_vel_joy` | PS5 via `/joy` | 100 |
| `/cmd_vel_gui` | GUI via `/rover/joy_gui` | 90 |
| `/cmd_vel_smoothed` | Nav2 | 10 |

Configured in `config/twist_mux.yaml`.

## Changes on 11/11 (night): why it circled, stopped early and gave up

Found in the Nav2 logs (`~/.ros/log/`), not guessed:

| What Peter saw | Cause | Change |
|---|---|---|
| Stops well before things, then backs up and turns | The path follower's own check ("collision ahead!") aborted the drive within 0.3 s of any hit on the costmap | `use_collision_detection: false`, `failure_tolerance: 1.0`. collision_monitor (live LiDAR) still slows and stops it, as in manual |
| Turns INTO the obstacle, half-circles | Recovery was a fixed list: back up, turn left 30°, turn right 60°, ..., turn left 90° | New "turn away" step in `rover_master_node.py`: reads one LiDAR scan and turns towards the side with more room. No blind spins |
| Keeps changing route | The tree planned again every second and took the newest plan | Keeps the route; plans again only if the goal changes or the route is blocked (`IsPathValid`) |
| Goal fails at once, rover never moves | `default_server_timeout: 20` ms; the loaded Pi answered later than that | 300 ms |
| Circles for a minute on a goal in the dark area | No route exists; 12 recovery rounds | 6 rounds, and the page refuses goals that aren't on mapped open floor |
| Planner's route refused by the stop strip | Stop strip half-width 0.38 m > planner clearance 0.342 m | Strip half-width 0.33 m |
| Corners clip things when turning on the spot | No stop zone for turning | Four `Turn*` zones: the area a corner swings into, checked only for the turn direction that swings into it |
| Auto-map stops after seconds | explore_lite read Nav2's costmap, where it only walks cells of cost 0 | Reads `/map`; ignores edges under 0.5 m; prefers the nearest; re-picks every 10 s, not 3 s; the page says "auto-map done" |
| Slow, late reactions | YOLO used 1.1-1.5 of 4 cores | `yolo_threads:=2` (default), idle threads sleep |

To undo all of it: the files as they were are in the laptop scratchpad copy `config-before-2211/` (ask Claude), or `git diff` in the worktree.
