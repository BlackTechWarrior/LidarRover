# Running the trial on the Pi (and going back)

## Layout on the SD card

```
~/rover_trial/
  run.sh              start the trial (one terminal)
  LidarRover/         this branch (peter/trial), copied from the laptop; its own colcon build
  models/             yolo26n.pt + yolo26n_ncnn_model (416)
  pydeps/             ncnn + pnnx for the camera process only
  maps/               maps saved from the trial GUI
  bench/              camera benchmarks (can be deleted)
```

Untouched: `~/lidar_rover` (the team's repo + build), `~/rover_gui`, `~/camera_demo`, `~/yolo-env`.
Added system-wide on 11/11: the `ros-jazzy-twist-mux` package (nothing in the old setup uses it).

## Start / stop

```bash
~/rover_trial/run.sh                  # then open http://<pi-ip>:8080
~/rover_trial/run.sh radar:=true      # options: run.sh --show-args
```
Ctrl-C stops everything. Foxglove still works on :8765.

## Go back to the original

Stop the trial (Ctrl-C), then start the team's setup the way it always was. To remove the trial
completely: `rm -rf ~/rover_trial` (and optionally `sudo apt remove ros-jazzy-twist-mux`).

## Update the trial from the laptop

From the laptop, in `cse4317/LidarRover-trial`:
```bash
rsync -a --delete --exclude .git --exclude 'ros2_ws/build' --exclude 'ros2_ws/install' --exclude 'ros2_ws/log' \
  ./ lidarrover@lidarrover.local:rover_trial/LidarRover/
ssh lidarrover@lidarrover.local '~/rover_trial/LidarRover/pi/install.sh'
```
`pi/install.sh` rebuilds and refreshes `run.sh`. GUI-only changes don't even need that (symlink install):
reload the page.

## Deciding whether to keep it

Compare the same drives with both setups (same room, same obstacles):
- drive at a wall in manual (old: hits it; trial: stops ~17 cm short),
- goal around a box, person stepping in front, E-stop in auto,
- camera fps / how far away a person is detected,
- how many terminals and steps it took to start.

If it's worth keeping, the branch `peter/trial` can be pushed and merged like PR #1.
