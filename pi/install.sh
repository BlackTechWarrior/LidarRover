#!/usr/bin/env bash
# Build the trial on the Pi after copying the code to ~/rover_trial/LidarRover. Safe to re-run.
set -e
TRIAL=~/rover_trial
SRC=$TRIAL/LidarRover
mkdir -p "$TRIAL/models" "$TRIAL/maps" "$TRIAL/pydeps" "$TRIAL/experience"

source /opt/ros/jazzy/setup.bash
(cd "$SRC/ros2_ws" && colcon build --symlink-install --packages-select rover_bringup)

install -m 755 "$SRC/pi/run.sh" "$TRIAL/run.sh"

# YOLO weights + NCNN export (once). ncnn/pnnx go in pydeps, not the team's yolo-env.
[ -f "$TRIAL/models/yolo26n.pt" ] || cp ~/yolo26n.pt "$TRIAL/models/"
if [ ! -d "$TRIAL/pydeps/ncnn" ]; then
  ~/yolo-env/bin/pip install -q --no-deps --target "$TRIAL/pydeps" ncnn pnnx
fi
if [ ! -d "$TRIAL/models/yolo26n_ncnn_model" ]; then
  (cd "$TRIAL/models" && PYTHONPATH="$TRIAL/pydeps" YOLO_AUTOINSTALL=false ~/yolo-env/bin/python3 \
    "$SRC/ros2_ws/src/rover_bringup/scripts/yolo_camera_node.py" --model yolo26n.pt --imgsz 416 --export)
fi
echo "Trial ready: ~/rover_trial/run.sh"
