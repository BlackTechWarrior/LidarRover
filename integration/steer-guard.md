# Steer guard: the direction-aware safety check (11/12)

## What was wrong

Until 11/12 the stop logic was Nav2 collision_monitor's fixed zones: a strip ahead of the bumper
(and one behind), two slow zones, four turn zones. A zone refuses by **where a LiDAR point is**,
not by **where the rover is going**:

- The front strip refused every forward command while 3 points were in it, whatever the steering.
  Facing a wall at an angle, "forward and left" (which steers clear) was refused exactly like
  "straight at it". The only move that worked was reversing.
- In auto the same thing: Nav2 asked for the steering correction, the strip refused it, the rover
  sat for a few seconds, the recovery backed it up, Nav2 tried again.

## What it does now

`steer_guard_node` sits between twist_mux and collision_monitor:

```
PS5 / web GUI / Nav2 -> twist_mux -> /cmd_vel_mux -> steer_guard -> /cmd_vel_guard
     -> collision_monitor (footprint backstop) -> /cmd_vel_safe -> rover_master_node -> Arduino
```

For every command it plays the motion forward one second against the newest LiDAR scan
(`rover_guard.py`). A point only counts if the motion brings the chassis **closer** to it and
inside the safety box (15 cm ahead of the leading edge, 4 cm elsewhere).

| Rule on `/rover/guard` | Meaning |
|---|---|
| `clear` | Nothing on the path. The command passes untouched. |
| `slow` | Something on the path with time to spare: speed scaled down, never below what moves the wheels. |
| `ease` | The arc asked for is refused, but half the turn at the same speed is safe: that is sent, so the rover keeps rolling. |
| `steer` | The arc asked for is refused, but turning that way on the spot is safe: the turn alone is sent. The forward part returns by itself when the nose is clear. |
| `stop` | The move itself would bring the chassis into something. Held for 0.4 s so it doesn't stutter. |
| `no_scan` | No LiDAR scan for 1 s: nothing moves. |

Because the motors are open-loop, a move must be safe at 1.3 x the asked speed and at both the
asked turn rate and half of it (what the rover really delivers on the spot).

## What did not change

- Stop latch and manual lock (twist_mux locks), `/rover/stop`, resume.
- collision_monitor still runs after the guard with `FootprintApproach` (the chassis outline
  against the command really sent) and its own stale-scan stop.
- rover_master_node's 0.5 s command watchdog.
- Radar and camera: display only, as before.

## Also changed with it

- The supervisor (`rover_autonomy_node`, `rover_escape.py`) judges its escape moves with the same
  check, so it no longer picks moves the safety layer refuses.
- Bump memory stays on by default (`bump_memory:=false` turns it off).
- GUI switches: "slow down near obstacles" and "block turns near obstacles" now set the guard's
  `slow_down` and `check_turns`.

## Going back

`~/rover_trial/run.sh guard:=zones` runs the fixed zones exactly as before. No rebuild.

## Tests

```
python3 sim/test_guard.py                 # cases A-F, the check alone (needs numpy)
sim/run_sim.sh test manual corner         # the same through the whole stack, in the pretend room
EXTRA="guard:=zones" sim/run_sim.sh test manual corner    # the old behaviour, for comparison
```

Not covered by the simulator: tyre scrub, real LiDAR noise, things below the LiDAR's beam.
