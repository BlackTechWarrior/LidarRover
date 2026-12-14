#!/usr/bin/env bash
# Run the rover's whole software stack in a made-up room, no rover needed.
#   sim/run_sim.sh                      start it (GUI on http://localhost:8080, Ctrl-C stops)
#   sim/run_sim.sh test [scenario ...]  start it, run sim/scenario.py, print pass/fail, stop
#   WORLD=l_room sim/run_sim.sh         another room (see sim/fake_lidar.py)
#   RANGE=3.0 sim/run_sim.sh test explore   a LiDAR that only sees 3 m, so auto-map has to drive
#   EXP_DIR=/some/folder sim/run_sim.sh ...  keep what the rover learns between runs (default: forgotten)
# First:  docker build -t rover-sim sim/
set -e
REPO=$(cd "$(dirname "$0")/.." && pwd)
MODE=${1:-run}; [ $# -gt 0 ] && shift
docker run --rm -i --name rover-sim -p 8080:8080 -p 9090:9090 \
  -v "$REPO":/repo:ro ${EXP_DIR:+-v "$EXP_DIR":/tmp/experience} -e WORLD="${WORLD:-two_rooms}" -e SELF_HIT="${SELF_HIT:-}" -e EXTRA="${EXTRA:-}" -e SCAN_TOPIC="${SCAN_TOPIC:-}" -e RANGE="${RANGE:-12.0}" -e LOGLINES="${LOGLINES:-}" -e PLANLINES="${PLANLINES:-}" \
  -e MODE="$MODE" -e SCENARIOS="$*" rover-sim bash -c '
    set -e
    source /opt/ros/jazzy/setup.bash; source /opt/explore_ws/install/setup.bash
    mkdir -p /ws/src && cp -r /repo/ros2_ws/src/rover_bringup /ws/src/ && cp -r /repo/radar /repo/rover_gui /
    # the package expects radar/ and rover_gui/ three folders up from itself
    mkdir -p /ws3/ros2_ws/src && mv /ws/src/rover_bringup /ws3/ros2_ws/src/ && mv /radar /rover_gui /ws3/
    cd /ws3/ros2_ws && colcon build --packages-select rover_bringup >/tmp/build.log 2>&1 || { cat /tmp/build.log; exit 1; }
    source install/setup.bash
    python3 /repo/sim/fake_lidar.py --ros-args -r scan:=${SCAN_TOPIC:-scan_raw} -p world:=$WORLD -p max_range:=$RANGE ${SELF_HIT:+-p self_hit:="$SELF_HIT"} &
    ros2 launch rover_bringup full_rover.launch.py dry_run:=true dry_run_moves:=true lidar:=false \
        use_joy:=false foxglove:=false experience_dir:=/tmp/experience $EXTRA > /tmp/stack.log 2>&1 &
    if [ "$MODE" = test ]; then
      code=0; python3 /repo/sim/scenario.py $SCENARIOS || code=$?
      echo "---- experience"; cat /tmp/experience/journal.jsonl 2>/dev/null | tail -40
      echo "---- learned (situation -> move -> [worked, failed])"; cat /tmp/experience/escape_stats.json 2>/dev/null || true; cat /tmp/experience/lidar_self_mask.json 2>/dev/null || true
      echo "---- slam"; grep -a "slam_toolbox" /tmp/stack.log | tail -8
      echo "---- planner"; grep -a "planner_server\|global_costmap" /tmp/stack.log | grep -a "WARN\|ERROR" | tail -${PLANLINES:-12}
      echo "---- supervisor log"; grep -a "rover_autonomy_node" /tmp/stack.log | tail -${LOGLINES:-60}
      exit $code
    else
      tail -f /tmp/stack.log
    fi'
