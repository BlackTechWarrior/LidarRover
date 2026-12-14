# Rover web GUI

A full-screen map of what the rover sees, with everything you'd otherwise do
from a terminal on top: start and stop the rover's software, drive, explore,
send goals, save and load maps, read logs, restart or shut down the rover's
computer. It runs in any browser on the rover's network, so there's nothing to
install on the laptop or phone you use. The same page runs the rover from the
Raspberry Pi 5 (Jazzy) or the Jetson Orin Nano (Humble); see
[Pi or Jetson](#pi-or-jetson).

```
browser ── http :8080 ──> rover-web.service   (always on: serves the page, starts/stops the stack,
        │                                       saves/loads maps, logs, power)
        └─ ws   :9090 ──> rosbridge            (comes up with the stack; every ROS topic the page uses)
```

## One-time setup on the Pi and the Jetson

Same steps on both; `$ROS_DISTRO` is `jazzy` on the Pi and `humble` on the Jetson.

```bash
# everything full_rover.launch.py starts (rosbridge is the page's link to ROS)
sudo apt install ros-$ROS_DISTRO-rplidar-ros ros-$ROS_DISTRO-slam-toolbox ros-$ROS_DISTRO-navigation2 \
    ros-$ROS_DISTRO-nav2-bringup ros-$ROS_DISTRO-joy ros-$ROS_DISTRO-foxglove-bridge \
    ros-$ROS_DISTRO-rosbridge-suite python3-serial python3-psutil
# explore_lite is built from source: see ../EXPLORATION_SETUP.md
# only where the RealSense is plugged in (the Jetson, usually):
sudo apt install ros-$ROS_DISTRO-realsense2-camera ros-$ROS_DISTRO-image-transport-plugins
cd ~/LidarRover/ros2_ws                              # wherever this repo is cloned
colcon build --symlink-install --packages-select rover_bringup
source install/setup.bash
./src/rover_bringup/systemd/install_rover_web.sh --allow-power
```

The installer sets up `rover-web.service`, which starts when the computer boots and
prints the addresses to open. `--allow-power` lets the page restart and shut
down the computer (it adds a sudoers rule for exactly those two commands); leave it
off if you'd rather not. Run it from the shell you normally use for ROS: it
copies `ROS_DOMAIN_ID` and `RMW_IMPLEMENTATION` from there.
`--symlink-install` means edits to `rover_gui/` show up on a browser refresh.

## Using it

1. Power the rover and wait about a minute for its computer to boot.
2. On any laptop or phone on the same Wi-Fi, open `http://<rover address>:8080`.
3. Press **start**. About 15 seconds later the map appears.

To skip step 3, turn on **settings → start on boot**.

| Control | How |
|---|---|
| Drive | Left pad up/down for speed, right pad left/right to steer. A controller plugged into the laptop works too: left stick speed, right stick steer, ✕ switches mode, ○ stops. Keyboard: turn on **settings → keyboard**, then hold W A S D or the arrows. |
| Stop | The red button or `space`. It zeroes the drive command, turns exploration off and switches the rover to manual (`/rover/stop`), so a Nav2 goal can't drive it either. The button then reads **resume**: press and hold it (or press `r`) to drive again. |
| Explore | `explore` starts or stops explore_lite. It switches the rover to auto first if it was in manual. |
| Go to a spot | `set goal`, then click where the rover should go. It ends up facing the way it drove there (Nav2's `use_final_approach_orientation`). Also switches to auto. |
| Headlights | The bulb button (or `h`) steps through off, on and auto (the button shows × for off, A for auto, and lights up while the lights are on); **settings → headlights** picks one directly and shows what the Arduino reports. The Arduino runs auto itself from its light sensor, so it keeps working without the page. Until the firmware has [`firmware/headlights.h`](../firmware/headlights.h), settings says "no reply from the Arduino yet". |
| Camera | The camera button (or `c`) shows the RealSense picture in a corner. The driver starts with the rover when **settings → camera** is on (it is on by default wherever `realsense2_camera` is installed). The page reads `/camera/camera/color/image_raw/compressed`; open it with `?camera=<topic>` for another, such as YOLO's annotated image. Only subscribed while it is open. |
| Map / costmap | The layers button (or `l`). |
| Map view | North up by default: the whole mapped area, centred and straight, and it re-fits itself as the map grows while exploring. Drag to pan, scroll or pinch to zoom (`+` / `−` on a keyboard); `recenter` (or `1`) puts the fitted view back. |
| Heading up | The compass (top right, or `n`) switches to a driving view: locked on the rover and turned so it always points up, so up is forward and left is left. `recenter` fits the map around the rover. The compass's red tip points north. |
| Save a map | The map button (or `p`) → name → save. It's stored on the rover in `~/maps/<name>/`, and a PNG + YAML copy downloads to your device. |
| Load a map | Same panel → load. Put the rover back where that map was started first. |
| Speed | Always shown top left: the speed and turn rate the rover is actually being sent, and the command round trip time. |
| Stats | The pulse button (or `i`): CPU, memory, temperature, processes. |
| Settings | The gear (or `,`): split pads or one stick, keyboard on/off, the rover (Pi or Jetson, start / restart / stop, PS5 controller, camera, start on boot, logs, restart or shut down the computer), and the rover's address. |

`?` lists every keyboard shortcut.

### What the settings replace

| In the page | What it runs on the rover |
|---|---|
| start rover | `ros2 launch rover_bringup full_rover.launch.py use_joy:=<setting> camera:=<setting> web:=false` |
| stop | Ctrl-C on that launch (SIGINT, then SIGTERM and SIGKILL if it hangs) |
| PS5 on the Pi / Jetson | `use_joy:=true` / `false`, applied on the next start. Off means only the page drives, so the two don't fight over `/joy`. |
| camera | `camera:=true` / `false`, applied on the next start: the RealSense driver (`realsense2_camera`). |
| logs | the launch's output (also `journalctl -u rover-web -f`) |
| restart / shut down the Pi / Jetson | `sudo systemctl reboot` / `poweroff` |

## Pi or Jetson

**settings → computer** switches between the two. Each rover runs its own copy
of this page and its own `rover-web.service`, so the switch opens the page from
the other rover: start / stop, maps, logs and the map view all follow. The
first time you pick one, the page asks for its address; after that it's one
click. A copy of the page that isn't served by a rover (Live Preview, a file)
only moves its ROS link. `?rover=pi` or `?rover=jetson` picks one from the URL.

What differs between the two is handled on the rover, not in the page:

| | Pi 5 | Jetson Orin Nano |
|---|---|---|
| ROS | Jazzy | Humble |
| Nav2 params | `config/nav2_params.yaml` as is | the same file; the launch swaps in Humble's names for 6 plugins (`nav2_behaviors/*`, `nav2_navfn_planner/NavfnPlanner`) |
| labels in the page | "Pi" | "Jetson", from `/proc/device-tree/model` |

The camera works the same on both: the switch is on by default wherever
`realsense2_camera` is installed (usually just the Jetson) and greyed out where
it isn't.

Tune Nav2 on either; there's one params file. When a setting changes, keep
the plugin names in the Jazzy (`::`) spelling.

## Without the service

`ros2 launch rover_bringup full_rover.launch.py` still works from a terminal
and serves the page itself (`web:=true`, the default). That copy can't start or
stop the stack, so the settings show the launch options instead.

| Launch option | Default | |
|---|---|---|
| `use_joy` | `true` | start `joy_node` for a PS5 paired to the rover |
| `lidar_port` | `/dev/ttyUSB0` | the RPLidar's serial port |
| `camera` | `false` | start the RealSense driver (`realsense2_camera`) |
| `web` | `true` | serve the page from this launch |
| `web_port` | `8080` | port the page is served on |
| `rosbridge_port` | `9090` | port the page talks ROS on (open the page with `?port=` if you change it) |
| `gui_dir` | installed copy | serve the page from another folder |
| `maps_dir` | `~/maps` | where saved maps go |

## No venue Wi-Fi

- **A name instead of an IP:** `sudo apt install avahi-daemon`, then open
  `http://<pi hostname>.local:8080`.
- **The rover as its own hotspot** (only if NetworkManager runs the Wi-Fi; check
  with `nmcli device status`). While it's on, the rover is off its usual network.
  ```bash
  sudo nmcli device wifi hotspot ifname wlan0 ssid rover-demo password <8+ characters>
  ```
  Teammates join `rover-demo` and open `http://10.42.0.1:8080`.
- If a firewall is on (`sudo ufw status`): `sudo ufw allow 8080,9090/tcp`.

Anyone on the rover's network can use the page, including stopping the
software and (with `--allow-power`) shutting the computer down. That's fine on a
team hotspot; think twice on a shared network.

## Working on the page without the rover

Open `index.html?demo` (VS Code Live Preview works). It loads `demo-ros.js`, a
fake rover in a two-room floor plan that answers every control on the page,
including start / stop and logs. Nothing is sent anywhere. `&warmup=0` starts
with an empty map.

## Files

| File | |
|---|---|
| `index.html` | The whole page |
| `roslib.min.js` | roslibjs 1.4.1, bundled so the page works with no internet |
| `demo-ros.js` | The fake rover for `?demo` |
| `fonts/` | Mona Sans |
| `../ros2_ws/src/rover_bringup/scripts/rover_web_node.py` | The web server: page, stack control, maps, logs, power |
| `../ros2_ws/src/rover_bringup/systemd/install_rover_web.sh` | Installs it as `rover-web.service` |
| `../firmware/headlights.h` | Headlights for the Arduino: off / on / auto, the `l` and `h` serial lines |
