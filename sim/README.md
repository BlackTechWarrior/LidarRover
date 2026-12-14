# The rover without the rover

Runs the real software (Nav2, SLAM, twist_mux, collision_monitor, explore_lite, the master node,
the supervisor, the GUI) on a laptop, in a made-up room. Only two things are pretend:

- **the motors**: `rover_master_node` with `dry_run:=true dry_run_moves:=true` "moves" exactly as
  commanded (no slip, no tyre scrub);
- **the LiDAR**: `sim/fake_lidar.py` publishes the scan a LiDAR would see in the room.

So it tests decisions (does it back out, does it find the way round, does auto-map finish), not
physics. A change that fails here will fail on the rover; one that passes here still needs a real
drive.

```
docker build -t rover-sim sim/        # once, ~10 min
sim/run_sim.sh                        # GUI on http://localhost:8080
sim/run_sim.sh test                   # all scenarios in sim/scenario.py, prints ok / FAIL
sim/run_sim.sh test blocker wedged    # just these
WORLD=l_room sim/run_sim.sh           # another room
SELF_HIT=0,0.36 sim/run_sim.sh test simple   # a rover part in the LiDAR's view, dead ahead at 36 cm
python3 sim/test_escape.py            # the escape logic alone; needs only Python
```

Scenarios: `simple` (a goal), `unreachable` (a goal outside the room), `blocker` (a box lands on
the route and stays), `person` (something crosses the route for 3 s), `wedged` (boxes on three
sides), `explore` (auto-map both rooms and come back).

Drop obstacles in by hand while it runs (coordinates in metres from the rover's starting spot):

```
docker exec rover-sim bash -c 'source /opt/ros/jazzy/setup.bash; ros2 topic pub -1 /sim/world std_msgs/String "{data: \"{\\\"add\\\": {\\\"name\\\": \\\"box\\\", \\\"box\\\": [1.0, -0.2, 1.3, 0.2]}}\"}"'
```
