# MavSentry

**A rover that scouts a building for you.** MavSentry is a ground rover that explores an indoor
space on its own. As it drives, it builds a 2D floor map, streams live video, and detects people
with a camera (YOLO) and a 24 GHz radar. The operator follows along in a web browser.

CSE 4316/4317 Senior Design, UTA, Summer–Fall 2026. Team Rovin: Peter Moses, Akilan Ramasamy, Harmon Joseph.

![wiring](docs/wiring_schematic.png)

## What's in here

| Folder | What it is |
|---|---|
| `ros2_ws/src/rover_bringup/` | The ROS 2 package: one launch file (`full_rover.launch.py`) that starts everything, our nodes in `scripts/`, and the SLAM / Nav2 / twist_mux settings in `config/` |
| `rover_gui/` | The web page the operator uses (map, camera, radar dots, drive sticks, modes, stop). Served by the rover on port 8080 |
| `radar/` | HLK-LD2450 radar driver (`ld2450.py`) and a stand-alone viewer for testing it on a laptop |
| `camera/` | YOLO weights (`yolo26n.pt`). The camera node itself is `scripts/yolo_camera_node.py` |
| `firmware/` | Arduino Due drive sketch and its serial protocol (see `firmware/README.md`) |
| `pi/` | `install.sh` (build) and `run.sh` (start everything with one command), plus small tools |
| `sim/` | Runs the whole stack on a laptop in Docker with a simulated LiDAR. No rover needed |
| `docs/` | Wiring schematic, logic block diagram, and notes on the safety chain, camera, radar, maps and auto-recovery |

### The nodes we wrote (`scripts/`)

| Node | Job |
|---|---|
| `rover_master_node.py` | Bridge to the Arduino Due: sends drive commands, reads encoders and publishes odometry, owns manual/auto mode and the latched stop, stall guard, LED mode |
| `rover_web_node.py` | Serves the GUI and a small HTTP API (maps, stop/resume, settings) |
| `yolo_camera_node.py` | Webcam capture, YOLO person detection (NCNN), MJPEG video for the GUI, detections to ROS |
| `radar_node.py` | Reads the LD2450 and publishes the people it tracks (only while the rover is stopped) |
| `rover_autonomy_node.py` | Supervisor for autonomous runs: picks frontiers to explore, re-sends goals, escapes when stuck, returns to the start |
| `steer_guard_node.py`, `rover_guard.py`, `rover_escape.py` | Direction-aware safety check and the geometry used to back out of tight spots |
| `scan_filter_node.py` | Removes the rover's own parts from the LiDAR scan |

## Hardware

- Dr Robot Jaguar 4×4 chassis (four DC motors with encoders), 6S LiPo battery
- Raspberry Pi 5 (we used 16 GB), on a 64 GB+ SD card or a USB SSD
- Arduino Due + two Sabertooth 2×25 motor drivers
- Slamtec RPLIDAR A1M8 (USB)
- Logitech C922 webcam (USB)
- HLK-LD2450 24 GHz radar + a 3.3 V USB-serial adapter (CP2102 / CH340)
- PS5 DualSense controller (Bluetooth), optional, since the web page has on-screen sticks
- Blue/red LED strips for the mode

How it's wired: [`docs/wiring_schematic.png`](docs/wiring_schematic.png). How the stop and drive logic fits
together: [`docs/logic_block_diagram.png`](docs/logic_block_diagram.png).

## Install from a blank system

These steps take a new Raspberry Pi 5 to a running rover. Commands run **on the Pi** unless they say otherwise.

### 1. Operating system

1. On any computer, use **Raspberry Pi Imager** to write **Ubuntu Server 24.04 LTS (64-bit)** to the SD card.
   In the Imager settings, set the hostname (`lidarRover`), a user (`lidarrover`), your Wi-Fi network,
   and turn on SSH.
2. Boot the Pi and log in over SSH: `ssh lidarrover@lidarrover.local` (or use its IP address).
3. Update and add the user to the serial and video groups:
   ```bash
   sudo apt update && sudo apt full-upgrade -y
   sudo usermod -aG dialout,video $USER
   sudo reboot
   ```
4. *If you see random crashes in system files* (we did): some SD cards misread at the Pi 5's fastest
   bus speed. Adding `dtoverlay=sd-no-uhs` at the end of `/boot/firmware/config.txt` (with a matching
   overlay that sets `no-1-8-v` on the SD host) fixed it for us. A USB SSD avoids the problem entirely.

### 2. ROS 2 Jazzy and the packages we use

```bash
sudo apt install -y software-properties-common curl
sudo add-apt-repository -y universe
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu noble main" \
  | sudo tee /etc/apt/sources.list.d/ros2.list
sudo apt update
sudo apt install -y ros-jazzy-ros-base ros-dev-tools \
  ros-jazzy-slam-toolbox ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-nav2-collision-monitor \
  ros-jazzy-twist-mux ros-jazzy-rplidar-ros ros-jazzy-rosbridge-server ros-jazzy-joy \
  ros-jazzy-foxglove-bridge ros-jazzy-vision-msgs \
  python3-serial python3-psutil python3-numpy python3-opencv python3-flask python3-venv
```

### 3. Python environment for YOLO

```bash
python3 -m venv ~/yolo-env
~/yolo-env/bin/pip install ultralytics opencv-python flask numpy
```

### 4. Get the code and build it

The scripts expect the code at `~/rover_trial/LidarRover` (the name comes from when this was our trial build).

```bash
mkdir -p ~/rover_trial
git clone https://github.com/BlackTechWarrior/LidarRover ~/rover_trial/LidarRover
cp ~/rover_trial/LidarRover/camera/yolo26n.pt ~/
bash ~/rover_trial/LidarRover/pi/install.sh
```

`install.sh` builds the ROS package, installs `run.sh` as `~/rover_trial/run.sh`, and exports the YOLO
model to NCNN at 416 px (this takes a few minutes the first time). Re-run it whenever you add files.

*Optional:* auto-map uses our own frontier explorer by default. To use `explore_lite` instead
(`explorer:=explore_lite`), build [m-explore-ros2](https://github.com/robo-friends/m-explore-ros2) in `~/ros2_ws`.
`run.sh` sources it if it's there.

### 5. Arduino Due

Flash `firmware/rover_due/rover_due.ino` from any computer with the Arduino IDE (steps in
`firmware/README.md`), then plug the Due's **programming port** into the Pi.

### 6. PS5 controller (optional)

```bash
sudo apt install -y bluez
bluetoothctl
# hold the controller's PS + Create buttons until the light flashes, then:
scan on
pair <MAC>    # the "DualSense Wireless Controller" entry
trust <MAC>
connect <MAC>
```

## Run it

```bash
~/rover_trial/run.sh radar:=true
```

That one command starts the LiDAR, SLAM Toolbox, Nav2, the safety chain, the camera with YOLO, the
radar, rosbridge and the web page. Ctrl-C stops everything. We run it inside `tmux` so it keeps going
when the SSH session closes (`tmux new -s rover`, start it, then `Ctrl-b d`).

Then, on a laptop or phone **on the same Wi-Fi network**, open `http://<pi-address>:8080`.

Useful options (`~/rover_trial/run.sh --show-args` lists all of them):

| Option | Effect |
|---|---|
| `radar:=true` | radar people detection (off by default) |
| `camera:=none` | run without the webcam |
| `dry_run:=true` | everything runs but nothing is sent to the motors |
| `autoheal:=false` | turn off the auto-recovery supervisor |
| `explorer:=explore_lite` | use explore_lite for auto-map |
| `ultrasonic:=two`, battery chip | supported in software, hardware **not installed** on our rover |

### Using the web page

- **manual / auto:** switch modes. In manual, the PS5 stick or the on-screen sticks drive the rover.
  Grabbing a stick while in auto takes over.
- **auto-map:** the rover explores until there's nothing left, then drives back to where it started.
- **set goal:** click a spot on the mapped floor and the rover drives there.
- **stop / resume:** stop latches. Nothing moves until you press resume.
- Maps can be saved and loaded. After loading a map, use "set rover position" to tell the rover where it is.
- LEDs: **red** = manual, **blue** = autonomous.

## Try it without the rover

The `sim/` folder runs the same launch file on a laptop with Docker and a fake LiDAR in a few test rooms:

```bash
cd sim && ./run_sim.sh test       # see sim/README.md
```

## How the safety chain works

Every drive command (PS5, web page or Nav2) goes through `twist_mux` (priority: stop lock 255, PS5 100,
web 90, manual lock 50, Nav2 10), then Nav2's `collision_monitor` (stops or slows the rover when LiDAR
points get into zones around it), then the master node (0.5 s command timeout, stall guard), and finally the Due
(stops the motors if no command arrives for 0.5 s). Any one of these can stop the rover on its own.
Details in [`docs/safety-chain.md`](docs/safety-chain.md).

## Known limitations / future work

- The LiDAR sees one horizontal slice, so very low obstacles can be missed. The ultrasonic sensor support is
  written but not installed.
- YOLO runs at a few frames per second on the Pi's CPU alongside SLAM and Nav2. A Jetson would help.
- Battery voltage sensing and a power dashboard are designed but the hardware wasn't added.
- The radar gives false readings sometimes, and only detects people through thin doors.
- The final Due sketch with the LED strip code was flashed from a teammate's laptop. See `firmware/README.md`.
