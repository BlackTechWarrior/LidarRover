# Three versions of the driving code, side by side (11/12)

- **Team** = `origin/main` 78373b7, what `~/lidar_rover` on the Pi was built from (not re-checked
  on the Pi on 11/12: it was off the network).
- **Middle ground** = the trial as it was on 11/11 at 19:51, before the radar went on the chassis.
  Recovered from a snapshot; kept in `../LidarRover-trial-snapshots/2026-11-11-1951-middle-ground/`.
- **11/11 late** = the trial after the 22:10-22:25 changes (the "too hesitant" one).
- **Now** = 11/12, with auto-heal. Simulator-tested only.

| | Team | Middle ground | 11/11 late | Now |
|---|---|---|---|---|
| Rover size Nav2 plans with | 0.50 x 0.40 m (the real one is 0.66 x 0.584) | real size + 5 cm | same | same |
| Safety check on manual driving | none | collision_monitor on everything | same | same |
| Stop zone ahead / behind | none (only "slow down", needs 6 points) | strip ±0.38 m wide, 21 cm deep | ±0.33 m | same |
| Turning on the spot near things | never refused | never refused | refused when a corner would sweep through 3+ points | same |
| Path follower aborts on "collision ahead" | yes | yes (aborted within 0.3 s) | no | no |
| Stopped how long before a recovery | 15 s | 8 s (+8 s retry) | 4 s (+4 s retry) | 3 s |
| Recovery | Nav2 default: wipe costmap, spin 90° left, wait 5 s, back up | back up, spin 30° left, spin 60° right, back up, wait, back up, spin 90° left | back up, turn on the spot to the roomier side, roll 30 cm, wait | one LiDAR-aware escape: reverse / reverse-and-swing / turn / curve off a wall |
| A recovery step that can't run (blocked) | ends the goal | ends the goal | ends the goal | can't end the goal |
| Recovery rounds per goal | 6 | 12 | 6 | 8, then the goal is re-sent while a route exists |
| Route | re-planned every second | re-planned every second | kept until blocked, then re-planned at once | kept; blocked → second look 1.5 s later → then re-planned |
| Goal Nav2 gave up on | stays given up | stays given up | stays given up | get clear, check a route exists, send again |
| Auto-map targets picked by | explore_lite | explore_lite | explore_lite | the supervisor (explore_lite re-sends an already-"reached" target for ever, and never forgets a failed one) |
| Auto-map reads | Nav2's costmap (found "no frontiers" within seconds near furniture) | same | the SLAM map | the SLAM map |
| Auto-map ends when | explore_lite's list is empty | same | same | the map has no reachable unexplored edge; never while the map simply isn't growing |
| After auto-map | stands where it stopped | same | same | drives back to where it started |
| Rover's own parts in the LiDAR scan | seen as obstacles | seen as obstacles | seen as obstacles | filtered out |
| Remembers anything between runs | no | no | no | which escape move works where, its own parts in the scan, counts |

## Why the middle ground covered more ground than 11/11 late

1. **It could always turn on the spot.** 11/11 late added the corner-sweep zones. They are right
   (a corner really does swing 15 cm outside the wheels), but the path follower starts almost every
   move with a turn on the spot, so anywhere within ~15 cm of a wall or chair it was refused, and
   the only recovery it had was... another turn on the spot.
2. **It had twice the recovery rounds** (12 vs 6) and blind spins that, by luck, often left it
   pointing somewhere free.
3. **No radar bracket in the LiDAR's slice yet** (if that is what happened: check
   `/rover/scan_filter` on the rover).

The team version covers ground for a different reason: it plans for a rover 16 cm shorter and
18 cm narrower than the real one and has no stop zone, so it drives through gaps the real chassis
only fits by touching things.

## What "now" keeps and what it changes

Kept from 11/11 late: every safety zone, exactly as it was. Nothing was loosened to make the rover
bolder. Changed: what the rover does *when* a zone refuses a move. It picks one of the moves that
is still allowed instead of repeating the refused one, and it no longer gives up while a route exists.

## Checked against Nav2 Jazzy (1.3.12, the installed sources and `nav2_tree_nodes.xml`)

- `RecoveryNode`: if the recovery child returns FAILURE, the node returns FAILURE → the goal aborts.
  `RoundRobin` passes a child's FAILURE up. Hence `ForceSuccess` round the escape.
- `BackUp` with `simulate_ahead_time: 0` doesn't check the costmap, so when collision_monitor holds
  it, it runs to its `time_allowance` (10 s) and fails.
- `Spin` / `BackUp` / `Wait` BT nodes take `server_name`, which is how the tree calls our `escape`
  action (same message type as Spin).
- `IsPathValid` has no cost or tolerance ports in Jazzy: one lethal or inscribed cell on the path
  makes it invalid. Hence the second look before re-planning.
- `GlobalUpdatedGoal` returns SUCCESS on its first tick and on a new goal; used twice in the tree,
  each copy keeps its own state.
- explore_lite (robo-friends/m-explore-ros2 `main`): a frontier is blacklisted on progress timeout
  or on an ABORTED goal with an error code; the blacklist is never cleared (only a restart);
  `explore/resume` pauses and resumes but keeps the list; it sends the frontier centroid as the goal
  even when that is closer than Nav2's 0.25 m "arrived" distance.
