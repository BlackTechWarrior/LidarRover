#!/usr/bin/env bash
# Start the TRIAL rover stack (everything in one terminal; Ctrl-C stops it all).
#   ~/rover_trial/run.sh                       lidar, SLAM, Nav2, safety chain, GUI on :8080, C922 + YOLO
#   ~/rover_trial/run.sh radar:=true           + radar dots
#   ~/rover_trial/run.sh camera:=none          without the camera
#   ~/rover_trial/run.sh autoheal:=false       the 11/11 driving, without the supervisor
#   ~/rover_trial/run.sh scan_filter:=false    raw LiDAR scan (no self-filter)
#   ~/rover_trial/run.sh explorer:=explore_lite   auto-map by explore_lite, as before
#   ~/rover_trial/run.sh lidar_x:=-0.10        LiDAR 10 cm behind the chassis centre (measure first)
#   ~/rover_trial/run.sh --show-args           every option
#   ~/rover_trial/run.sh --build               rebuild after copying new code, then start
#
# The team's original setup is untouched and still starts the old way (several terminals):
#   source ~/lidar_rover/ros2_ws/install/setup.bash && ros2 launch rover_bringup full_rover.launch.py
# Don't run both at once: they share the Arduino, LiDAR and camera.
set -e
# Start from a clean environment: if this terminal already sourced the team's workspace
# (~/lidar_rover or ~/ros2_ws, which both contain a rover_bringup), its copy could win over the trial's.
if [ -z "$ROVER_TRIAL_CLEAN" ]; then
  exec env -i HOME="$HOME" USER="$USER" LOGNAME="${LOGNAME:-$USER}" TERM="${TERM:-xterm}" LANG="${LANG:-C.UTF-8}" \
    PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" \
    ROVER_TRIAL_CLEAN=1 bash "$0" "$@"
fi
TRIAL=~/rover_trial
WS=$TRIAL/LidarRover/ros2_ws

source /opt/ros/jazzy/setup.bash
[ -f ~/ros2_ws/install/setup.bash ] && source ~/ros2_ws/install/setup.bash   # explore_lite

if [ "$1" = "--build" ] || [ ! -f "$WS/install/setup.bash" ]; then
  [ "$1" = "--build" ] && shift
  (cd "$WS" && colcon build --symlink-install --packages-select rover_bringup)
fi
source "$WS/install/setup.bash"

if [ "$1" = "--show-args" ]; then
  exec ros2 launch rover_bringup full_rover.launch.py --show-args
fi

if pgrep -f "lidar_rover/ros2_ws/install.*rover_master_node|camera_stream_ros.py" >/dev/null; then
  echo "The original rover stack (or its camera script) is running. Stop it first." >&2
  exit 1
fi

if pgrep -f "ros2 launch rover_bringup" >/dev/null; then
  echo "A rover stack is already running (tmux attach -t rover). Stop it first." >&2
  exit 1
fi

# Leftovers: when a run crashes, some of its programs can outlive it (their parent becomes PID 1)
# and keep the camera or LiDAR port busy, so the next start fails. With no launch running, every
# rover program whose parent is PID 1 is such a leftover: ask it to stop, then force it.
leftovers() {
  # launch_params_ = a params file written by ros2 launch (systemd services don't use those);
  # rover_trial = nodes given a config file from this trial (twist_mux)
  ps -eo pid=,ppid=,args= | awk '$2 == 1 && (($0 ~ /__node:=/ && $0 ~ /launch_params_|rover_trial/) || $0 ~ /rover_trial.*yolo_camera_node\.py/) {print $1}'
}
OLD=$(leftovers)
if [ -n "$OLD" ]; then
  echo "Stopping $(echo $OLD | wc -w) leftover program(s) from an earlier run: $(echo $OLD)"
  kill -INT $OLD 2>/dev/null || true
  for _ in 1 2 3 4 5; do [ -z "$(leftovers)" ] && break; sleep 1; done
  OLD=$(leftovers); [ -n "$OLD" ] && kill -KILL $OLD 2>/dev/null || true
fi

# The LiDAR and radar adapters look identical (both CP2102, serial "0001"), so the by-id name can
# point at the radar. Ask each adapter which one answers like an RPLidar. lidar_port:=... overrides.
LIDAR_ARG=()
if [[ " $* " != *" lidar_port:="* ]]; then
  LIDAR=$(python3 "$TRIAL/LidarRover/pi/find_lidar.py" 2>/dev/null || true)
  if [ -n "$LIDAR" ]; then
    echo "LiDAR on $LIDAR"
    LIDAR_ARG=(lidar_port:="$LIDAR")
  else
    echo "LiDAR didn't answer on any USB-serial port; using the default name." >&2
  fi
fi

exec ros2 launch rover_bringup full_rover.launch.py \
  "${LIDAR_ARG[@]}" \
  camera:=c922 \
  yolo_model:=$TRIAL/models/yolo26n.pt \
  yolo_pydeps:=$TRIAL/pydeps \
  maps_dir:=$TRIAL/maps \
  experience_dir:=$TRIAL/experience \
  battery_empty_v:=19.8 battery_full_v:=25.2 \
  "$@"
