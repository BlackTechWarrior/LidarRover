# Auto-heal: the rover that gets itself going again (11/12)

On by default in the trial. `run.sh autoheal:=false` gives the 11/11 behaviour back;
`run.sh scan_filter:=false` gives the raw LiDAR scan back. Tested in the simulator (`sim/`), **not yet
on the rover**.

## What was wrong (found by reading the code against Nav2's own sources)

| What you saw | Why |
|---|---|
| Hits something, then gives up on the goal | In Nav2 a recovery step that **fails** ends the whole goal on the spot. `BackUp` with a chair 20 cm behind can't finish, so it "failed" after 10 s of standing still, and that was the end of the trip. |
| "Thinking" for a long time before reacting | Stopped → 4 s until the path follower admits no progress → one pointless retry of the same thing (another 4 s) → only then a recovery. 8 s before anything happened, then up to 10 s of a blocked `BackUp`. |
| Always turned left to get out | Nav2's `Spin` turns a fixed way. 11/11's `turn_away` picked a side, but only turned on the spot, and next to a wall a rectangle can't turn on the spot either way (the far corner swings into the wall), so the turn zones refused it. |
| Room to back up, still sits there for ever | Nothing looked at which moves were still allowed. Forward blocked → the path follower keeps asking for forward. And once Nav2 aborted the goal, nothing re-sent it. |
| Not stuck at all, won't move | A few LiDAR points **inside** the chassis outline (the radar bracket or a cable in the LiDAR's slice) make collision_monitor's approach check read "already colliding": it scales every command to zero. Points 1-20 cm ahead of the bumper block forward for good. This started when the radar went on the chassis. |
| "The radar dot stops it" | Nothing in the drive chain listens to the radar. The dots only show once the rover has stood still, so they appear *because* it stopped. What stopped it was one of the rows above (or, with `camera_obstacles:=true`, a single false YOLO box, remembered for 4 s). |
| Route jumps to a long way round, then fails anyway | One noisy LiDAR point on the route made it "blocked" and re-planned at once; with a gap momentarily closed the only plan left was the long one. |
| Auto-map stops early | explore_lite crosses a target off **for good** after one failure and stops when its list is empty. A few aborted goals early on and it "finished" with half the room unmapped. |
| Camera "wants 29 fps" | 29 is what the camera delivers. 3-7 is how often YOLO looks (capped on purpose, see `camera.md`). The video was only refreshed once per YOLO pass, so it looked like 3-7 fps. |

## What happens now

### 1. Escape (`rover_escape.py`, action `escape` in `rover_autonomy_node.py`)

The rover has a menu of 12 moves: back, back while swinging the nose left/right, turn on the spot,
forward, forward arcs, and four gentle curves. Five times a second it

1. reads the LiDAR and works out which moves collision_monitor would refuse right now (the same
   zones as `nav2_params.yaml`);
2. plays each allowed move forward 1.5 s: does the 0.66 x 0.584 m rectangle touch anything?
3. scores where each would leave it: room around the rover, nose towards the route, a clear lane
   that way, and whether it un-blocks a move that is blocked now;
4. drives the best one.

It ends when Nav2's next move is possible again **and** the rover's centre is 0.42 m from everything
(closer than that, Nav2's planner counts the rover as "in collision" and finds no route to
anywhere; in a gap too narrow for that it settles for the most room it can get). Usually 1-3 s. Obstacle on the left → the
nose swings right, and the other way round. Alongside a wall → a gentle curve peels it off. Boxed in
on all four sides → it says so ("boxed in" chip), waits 3 s for room, and doesn't push.

It does **not** spin to look around: the LiDAR already sees 360°. A spin would show it nothing new.

Every command still goes velocity_smoother → twist_mux → collision_monitor → motors. If the escape
is wrong about a move, collision_monitor refuses it; the escape notices the rover isn't moving after
1.3 s and takes the next best move.

If Nav2 asks for an escape twice running at one spot and the escape sees nothing in the way, it moves
the rover ~0.5 m anyway: something is off that standing still won't fix.

### 2. Navigation tree (`config/navigate_autoheal.xml`)

- No progress for **3 s** → escape. No second 3 s wait first.
- The escape step can't "fail" the goal (`ForceSuccess`). 8 rounds per goal.
- Route blocked → wipe the costmap's remembered obstacles, wait 1.5 s, plan again. A passer-by or
  noise is gone by then and the short route stays; a real blocker gets a detour.

### 3. Goal keeper

Nav2 gave the goal up → get clear → wipe costmaps → ask the planner "is there a route?"

- Yes → send the goal again (toast "trying again (n)"). The count resets whenever the rover got
  0.5 m closer, so a long trip with several obstacles is fine; 4 tries without getting closer ends it.
- No, twice, 3 s apart → one more thing first: the rover moves ~0.5 m and asks again. SLAM only
  re-reads the room after 0.5 m or ~30° of movement, so a box that was taken away (or a person who
  left) stays on the map while the rover stands still, and a rover that won't move "because there is
  no route" would never find out. Still no → "no route to that goal". That is the only case it
  gives up early; a goal outside the walls is refused in about 5-10 s.

A goal that is active while the rover hasn't moved 15 cm in 15 s is cancelled and goes through the
same steps.

### 4. Auto-map, built into the supervisor (`explorer:=builtin`, the default)

explore_lite is no longer started (`run.sh explorer:=explore_lite` brings it back). Two things in it
couldn't be worked around from outside:

- it never forgets a target that failed once (only a restart clears its list);
- when the nearest unexplored edge is closer than Nav2's "arrived" distance (0.25 m), Nav2 answers
  "reached" without moving, and explore_lite sends the same target again, ten times a second, for
  ever. In the simulator that happened right after start-up, when SLAM's map is still a small patch.

The built-in one repeats: find on the SLAM map the unexplored edges the rover can reach (walking
through free cells from where it stands; edges shorter than 0.5 m don't count), drive to the nearest,
look again.

- An edge that disappears while driving (mapped from a distance) is dropped at once.
- An edge right next to the rover: the rover turns / rolls ~0.5 m so SLAM takes new scans. A short
  edge still there after 3 looks and 45 s is a sliver the LiDAR can't fill; it is left alone.
- A target that failed is tried again in the next pass. A new pass starts only if the map grew.
- **Done = no reachable edge left**: the mapped area is closed. Then it drives back to where it stood
  when auto-map was pressed ("auto-map done · returning" → "back at the start").

Simulator, two rooms joined by a doorway, LiDAR limited to 5 m: both rooms mapped (46 of 48 m²),
closed, back at the start, 1.6 minutes.

Worth knowing: SLAM runs in "sync" mode (every scan is processed, in order). In the simulator its
map was up to 20 s behind at start-up. On the Pi at 85 % CPU it may lag more; if the map on the GUI
trails the rover, `online_async` is the thing to try.

### 5. LiDAR self-filter (`scan_filter_node.py`)

`/scan_raw` → `/scan`. Drops returns inside the chassis box, and learns beams that keep the same
short range while the rover drives 0.3 m **straight** and turns 35° (or turns 115° on the spot).
Straight driving alone can be fooled by a wall alongside, a curve alone by whatever sits at the
centre of the curve (the simulator caught it "learning" a box corner that way), the pair can't.

Simulator: a fake part 25 cm ahead of the LiDAR (inside the outline): without the filter the rover
never moves; with it, it drives normally. A fake part 12 cm ahead of the bumper: learned after one
escape, then normal. Learned beams are kept in `experience/lidar_self_mask.json`. **Delete that file after
moving anything on the chassis.**

### 5b. SLAM that didn't start

slam_toolbox sometimes stays half-started (in the simulator, 3 starts in about 25: it logs
"Configuring" and never "Activating", so there is no map). 25 s after start with no map position,
the supervisor checks its state and activates it.

### 5c. Only the Nav2 servers the rover uses

Nav2's own launch file starts ten servers in one chain; the rover uses six (controller, planner,
behaviours, navigator, velocity smoother, collision monitor). In one simulator start the unused
`route_server` hung while being configured, the chain never reached collision_monitor, and the rover
could not move at all. The launch file now starts the six itself. `run.sh nav2_all_servers:=true`
goes back to Nav2's own launch.

### 6. Radar and camera false alarms

- Radar dot: 5 frames in a row, rover still 1.5 s, 0.4-6 m, and the LiDAR must see something
  within 0.5 m of it. The rest is counted as "false dots dropped" (hover the radar chip).
- Camera obstacle (`camera_obstacles:=true`): the same spot in 3 YOLO passes within 1.5 s,
  confidence ≥ 0.5, remembered 3 s (was: one pass, 4 s).
- A camera "person" (or other tall thing) must also have LiDAR points within 0.5 m of where it
  stands; low things (bag, ball) don't, because those are what the LiDAR misses.
- In manual, the chip says which way is still open: "obstacle · free: back, turn right".
- The "obstacle: stopped" chip says "stopped: not the LiDAR" when collision_monitor holds the rover
  but no LiDAR zone has points in it: then it is the camera or an ultrasonic.

### 7. Loaded maps

Load a map → 4 s later the supervisor compares the LiDAR with the map at the rover's supposed spot.

- Fits (≥ 55 % of points on walls): "map fits".
- Doesn't: "map doesn't fit here: set rover position". Click where it really is.
- Placed somewhere other than where the map was saved, and it fits → in auto it drives to the saved
  spot ("map fits · testing" → "map verified"). In manual it waits for auto (3 min).

### 8. What it remembers between runs (`~/rover_trial/experience/`)

| File | What |
|---|---|
| `journal.jsonl` | one line per event (also: SLAM woken up, "moved to refresh the map"): every escape (situation, moves, result), retry, stall, auto-map pass, map check, and every time a person took over while it was on a job |
| `escape_stats.json` | per situation (e.g. `F-L-` = forward and left-turn refused): how often each first move got the rover going. Worked = it travelled 0.35 m afterwards; failed = it needed another escape, or 8 s passed. The escape scores a move ×0.6 (never worked here) to ×1.4 (always worked). |
| `lidar_self_mask.json` | the rover's own parts in the LiDAR's view |
| `totals.json` | counts across runs: escapes, how many worked, retries, take-overs |

"Take-overs" is the number to watch: how often someone switched to manual while it had a goal or
was mapping. Hover the supervisor chip in the GUI for this run's numbers.

It learns which *move* works in which *situation*. It does not learn the building, and it never
overrides collision_monitor: learning only re-orders moves that are already allowed.

## CPU

Not measured (the Pi was off the network). Changed on reasoning alone:

- `rover_master_node` read the Due's serial port one byte per system call (`readline()`), and
  published odometry + TF once per encoder line. Now: one read per 50 ms loop, one odometry update
  per loop (the encoder counts are running totals, so nothing is lost). This is the likeliest cause
  of its ~65 % of a core. `/rover/system_stats` now carries `odom_hz` (encoder lines per second).
- Process table for the GUI every 3 s instead of every second.
- SLAM's map→odom transform at 20 Hz instead of 50; the unused 3-D voxel grid is no longer published.
- Camera asked for 15 fps instead of 30.
- Four unused Nav2 servers are no longer started (smoother, route, waypoint follower, docking).
- explore_lite's process is gone (built-in explorer); one Python node (the supervisor) is added.

## What the simulator runs showed (11/12)

`sim/run_sim.sh test`: auto-map of two rooms and back to the start, a plain goal, a box dropped on
the route, a block landing 7 cm in front of the bumper (4 times), boxes on three sides, something
crossing the route for 3 s, a goal outside the room. Each of these failed at least once on the way
and led to a fix described above. The simulator has perfect motors and a quick computer: it tests
decisions, not tyres or the Pi's load.

## Still to check on the rover

1. Deploy, `pi/install.sh` (new files), restart the stack.
2. `ros2 topic echo /rover/scan_filter`: `in_box` > 0 means a rover part IS in the LiDAR's slice
   (and is now ignored).
3. The escape speeds are 0.25 m/s and 0.7-1.0 rad/s; the gentle curves ask 0.25 rad/s while
   rolling. If the skid-steer doesn't follow the gentle curves, raise them in `rover_escape.py`.
4. LiDAR position: if it sits behind the chassis centre (photos suggested ~10 cm), every zone is
   shifted by that much. Measure, then `run.sh lidar_x:=-0.10` (one number: moves the LiDAR in TF, the escape geometry
   and the self-filter together).
