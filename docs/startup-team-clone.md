# Starting the rover from your own copy

Everything here runs from this folder on your laptop. No teammate laptop and no
GitHub push needed. Your laptop is only a browser plus `ssh` / `rsync`; ROS runs
on the rover.

**Part A is once per rover computer. Part B is every time.**

Commands are marked:
- 💻 **laptop**: your terminal (fish is fine)
- 🤖 **rover**: inside `ssh`, on the Pi or the Jetson (bash)

| | Pi 5 | Jetson Orin Nano |
|---|---|---|
| Login | `lidarrover@<ip>` (see [Network](#network); was `.74` in Aug, `.198` in Oct) | `teamrover@<ip>` (ask, or check the router) |
| ROS | `jazzy` | `humble` |
| Camera | not usually plugged in | RealSense |

Below, `ROVER` means that login, e.g. `lidarrover@192.168.1.74`.

---

## Network

There's no cable: `ssh` and the web page go over Wi-Fi. The Pi joins a network by
itself when it boots, and **your laptop has to be on that same network**. It knows two:

| Network | Where | Notes |
|---|---|---|
| `skynet` | SD lab | Password is on the "How to Cast to the SD Lab TVs" sign on the lab wall. Addresses are `192.168.1.x`. |
| `22` | anywhere | Peter's phone hotspot (ask Peter). iPhone: turn on **Maximize Compatibility**. Addresses are `172.20.10.x`. |

Campus Wi-Fi (eduroam) won't work: the Pi isn't on it. Check which network your
laptop is on with `💻 ip -4 addr | grep inet`. If nothing starts with `192.168.1.` or
`172.20.10.`, you're on the wrong one.

The Pi's address changes now and then. To find it:
- `💻 ssh lidarrover@lidarrover.local`. The hostname is `lidarRover`. This needs mDNS on
  your laptop, which Linux often lacks ("Could not resolve hostname").
- `💻 nmap -sn 172.20.10.0/28` on the hotspot, or `💻 nmap -sn 192.168.1.0/24` on skynet.
  Look for a new device.
- Once you're in, `🤖 hostname -I` prints its addresses.

**Adding another network.** The Pi's Wi-Fi is set by netplan; there's no NetworkManager,
so `nmcli` doesn't exist on it. Add a file, keeping the existing ones:

```
🤖 sudo tee /etc/netplan/60-<name>.yaml <<'EOF'
network:
  version: 2
  wifis:
    wlan0:
      dhcp4: true
      access-points:
        "<network name>":
          password: "<password>"
EOF
🤖 sudo chmod 600 /etc/netplan/60-<name>.yaml
🤖 sudo netplan apply
```

Can't log in? Power off, put the SD card in a Linux laptop, mount its `writable`
partition, and write the same file to `<mount>/etc/netplan/`.

---

## Part A — one-time setup on a rover computer

### A1. Power up and log in

1. Power the rover.
   > **TODO, ask a teammate:** the battery, switches and power-up order. Write them here.
2. Put your laptop on `skynet` (in the lab) or the hotspot. See [Network](#network).
3. Wait about a minute for the computer to boot, then from your laptop:
   ```
   💻 ssh ROVER
   ```
   - A blank screen, then a timeout, or "No route to host": you're on a different
     network from the Pi, or its address changed. See [Network](#network).
   - First connection: answer `yes` to the fingerprint question.

### A2. Check nothing else is running the rover

Your copy goes in its own folder, `~/LidarRover-peter`, so the teammates' setup on the
rover stays untouched. But only one program can own the Arduino and the LiDAR at a time:

```
🤖 ps aux | grep -E "ros2|rover_master|rplidar|slam_toolbox" | grep -v grep
```

If anything shows up, ask whoever started it, or stop it before Part B.

Also check the rover's ROS network settings. A6 copies them into the service, and ssh
already loads them from `~/.bashrc`:

```
🤖 env | grep -E "ROS_DOMAIN_ID|RMW_IMPLEMENTATION|ROS_LOCALHOST_ONLY"
```

Write down `ROS_DOMAIN_ID`. Anything that should see the rover's topics (Foxglove, rviz
on another machine) needs the same value.

### A3. Copy your code to the rover

On your laptop, from the class folder:

```
💻 rsync -av --exclude build --exclude install --exclude log \
       ~/classes/fall2026/cse4317/LidarRover/ ROVER:~/LidarRover-peter/
```

Run the same command again whenever you change code (see "Updating" at the bottom).

### A4. Install what the stack needs

```
🤖 ls /opt/ros                          # jazzy on the Pi, humble on the Jetson
🤖 source /opt/ros/jazzy/setup.bash      # or humble: whatever ls printed
🤖 sudo apt update
🤖 sudo apt install ros-$ROS_DISTRO-rplidar-ros ros-$ROS_DISTRO-slam-toolbox ros-$ROS_DISTRO-navigation2 \
       ros-$ROS_DISTRO-nav2-bringup ros-$ROS_DISTRO-joy ros-$ROS_DISTRO-foxglove-bridge \
       ros-$ROS_DISTRO-rosbridge-suite python3-serial python3-psutil python3-rosdep
```

Jetson only (the camera):

```
🤖 sudo apt install ros-$ROS_DISTRO-realsense2-camera ros-$ROS_DISTRO-image-transport-plugins
```

Serial port access for the Arduino and the LiDAR (log out and back in afterwards):

```
🤖 groups | grep -q dialout || sudo usermod -aG dialout $USER
```

### A5. Get explore_lite and build

explore_lite isn't in our repo; it's cloned at a pinned commit (see `EXPLORATION_SETUP.md`):

```
🤖 cd ~/LidarRover-peter/ros2_ws/src
🤖 git clone https://github.com/robo-friends/m-explore-ros2.git
🤖 git -C m-explore-ros2 checkout 326cf8a0b487c34246bb8f3326afbcd69576dc60
🤖 touch m-explore-ros2/map_merge/COLCON_IGNORE
🤖 cd ~/LidarRover-peter/ros2_ws
🤖 rosdep install --from-paths src --ignore-src -r -y     # if it asks, run: sudo rosdep init; rosdep update
🤖 colcon build --symlink-install
🤖 source install/setup.bash
```

The build should finish with `rover_bringup` and `explore_lite` and no errors.
(A3's rsync skips `build/`, `install/` and `log/`, so re-copying never touches this build.)

### A6. Install the web service

Run this in the same ssh shell, right after A5. It needs the workspace sourced, and it
copies the ROS settings from A2 into the service:

```
🤖 cd ~/LidarRover-peter/ros2_ws
🤖 ./src/rover_bringup/systemd/install_rover_web.sh --allow-power
```

It prints the addresses to open, e.g. `http://192.168.1.74:8080`. **Write the address down.**
From now on the web server starts by itself whenever the computer boots.
(`--allow-power` lets the page restart and shut down the computer. Leave it off if you'd rather not.)

### A7. Check the hardware is seen

```
🤖 ls -l /dev/ttyACM0 /dev/ttyUSB0      # Arduino, LiDAR
```

Both should exist. If the LiDAR has another name, set it in the page or the launch:
`lidar_port:=/dev/ttyUSB1`.

Done. You can `exit` the ssh session.

---

## Part B — every time

1. **Power the rover** and wait about a minute.
2. **Laptop or phone on the rover's Wi-Fi** (`skynet` or the hotspot, see [Network](#network)). Open `http://<rover address>:8080`.
3. **Press start.** About 15 s later the map appears.
   - Want it to start on its own? Turn on **settings → start on boot**.
4. **Check before driving.** In **settings**:
   - **computer** says the right machine (Pi · jazzy or Jetson · humble).
   - The status is **running**.
   - **PS5 on the Pi/Jetson** is off if you only drive from the page (stops the two fighting over control).
   - **camera** is on (Jetson).
5. **Drive.** The left pad sets speed and the right pad steers. Or turn on **settings → keyboard** and use W A S D.
   **Space** or the red button stops everything; hold it (or press `r`) to resume.

### Demo run

1. Put the rover where you want the map to start.
2. **explore**: it switches to auto and maps the room by itself.
3. **camera** button (`c`) shows the RealSense view (Jetson).
4. **headlights** button (`h`): off → on → auto. "no reply from the Arduino yet" means
   the headlight firmware isn't flashed; the rest still works.
5. **Map** button (`p`) → name → **save**. It's stored on the rover in `~/maps/<name>/` and a
   copy downloads to your laptop.
6. Switch computers with **settings → computer → Pi | Jetson**. It asks for the address the
   first time only.

### Shutting down

1. Page: **settings → stop** (or let shutdown do it).
2. **settings → shut down** (needs `--allow-power`), or `🤖 sudo poweroff` over ssh.
3. Wait about 20 s for activity to stop, then cut rover power.

---

## Updating after you change code

```
💻 rsync -av --exclude build --exclude install --exclude log \
       ~/classes/fall2026/cse4317/LidarRover/ ROVER:~/LidarRover-peter/
🤖 cd ~/LidarRover-peter/ros2_ws && source /opt/ros/$ROS_DISTRO/setup.bash \
       && colcon build --symlink-install --packages-select rover_bringup
🤖 sudo systemctl restart rover-web
```

Page-only changes (`rover_gui/`) just need the rsync and a browser refresh.

---

## When something's wrong

| You see | Do |
|---|---|
| Page won't load | Wrong IP, or a different Wi-Fi (see [Network](#network)). `🤖 systemctl status rover-web`. Firewall: `sudo ufw allow 8080,9090/tcp`. |
| **"the rover is off"** | Press start. |
| **"the rover stopped with an error"** | Open **logs**. The last lines name the part that died. |
| Error mentions `/dev/ttyACM0` | Arduino unplugged, or another program has it (A2). Not in `dialout`? See A4. |
| Error mentions `rplidar` / `/dev/ttyUSB0` | LiDAR unplugged, or on another port (`ls /dev/ttyUSB*`), see A7. |
| **"waiting for the map…"** forever | The LiDAR isn't spinning or SLAM didn't start. Check **logs** for `slam_toolbox`. |
| Map shows, but goals / explore do nothing | Nav2 isn't up. **Logs** should end with `Managed nodes are active`. Wait about 20 s after start. Also switch to **auto**. |
| Explore stops immediately | No frontiers left (room done), or the map is too small yet. Drive a little, then try again. |
| "can't reach the rover" after start | rosbridge didn't start: `sudo apt install ros-$ROS_DISTRO-rosbridge-suite`, then restart. |
| Camera: "no frames" | **settings → camera** on + restart. On the Pi there's usually no camera. |
| Need a terminal view | `🤖 journalctl -u rover-web -f` shows the same logs live. |

**Without the service** (e.g. for debugging):

```
🤖 sudo systemctl stop rover-web
🤖 cd ~/LidarRover-peter/ros2_ws && source install/setup.bash
🤖 ros2 launch rover_bringup full_rover.launch.py use_joy:=false camera:=true
```

The page is still at `:8080`, but it can't start or stop the stack from there.
Undo with `sudo systemctl start rover-web`.

**Remove everything from a rover computer:**
`🤖 ~/LidarRover-peter/ros2_ws/src/rover_bringup/systemd/install_rover_web.sh --uninstall`,
then delete `~/LidarRover-peter`.
