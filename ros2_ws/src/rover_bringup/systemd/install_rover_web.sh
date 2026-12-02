#!/usr/bin/env bash
# Installs rover-web.service: the web GUI server, run from boot, that starts
# and stops the rover's ROS stack from the browser (rover_web_node.py).
#
# Run it on the Pi as the user who owns the workspace, not as root:
#   ./install_rover_web.sh                 install and start it
#   ./install_rover_web.sh --allow-power   also let the page restart / shut down the Pi
#   ./install_rover_web.sh --uninstall     remove it
set -euo pipefail

UNIT=/etc/systemd/system/rover-web.service
SUDOERS=/etc/sudoers.d/rover-web
WS="$(cd "$(dirname "$0")/../../.." && pwd)"   # ros2_ws
USER_NAME="$(id -un)"
DISTRO="${ROS_DISTRO:-jazzy}"

die() { echo "error: $*" >&2; exit 1; }

allow_power=0
case "${1:-}" in
  --uninstall)
    sudo systemctl disable --now rover-web.service 2>/dev/null || true
    sudo rm -f "$UNIT" "$SUDOERS"
    sudo systemctl daemon-reload
    echo "removed rover-web.service"
    exit 0 ;;
  --allow-power) allow_power=1 ;;
  "") ;;
  *) die "unknown option $1 (use --allow-power or --uninstall)" ;;
esac

[ "$USER_NAME" != root ] || die "run this as the rover's user, not with sudo"
[ -f "/opt/ros/$DISTRO/setup.bash" ] || die "no ROS at /opt/ros/$DISTRO (set ROS_DISTRO?)"
[ -f "$WS/install/setup.bash" ] || die "build first: cd $WS && colcon build --symlink-install --packages-select rover_bringup"
ros2 pkg prefix rosbridge_server >/dev/null 2>&1 || echo "warning: rosbridge_server is missing; install it with: sudo apt install ros-$DISTRO-rosbridge-suite"

# carry over the ROS network settings from this shell, so the service's ROS
# graph matches what the team uses from a terminal
env_lines=""
for v in ROS_DOMAIN_ID RMW_IMPLEMENTATION ROS_LOCALHOST_ONLY ROS_AUTOMATIC_DISCOVERY_RANGE; do
  if [ -n "${!v:-}" ]; then env_lines+="Environment=$v=${!v}"$'\n'; fi
done

sudo tee "$UNIT" >/dev/null <<EOF
[Unit]
Description=Rover web GUI (serves the page, starts the ROS stack)
After=network-online.target
Wants=network-online.target

[Service]
Type=simple
User=$USER_NAME
WorkingDirectory=$HOME
${env_lines}ExecStart=/bin/bash -c 'source /opt/ros/$DISTRO/setup.bash && source $WS/install/setup.bash && exec ros2 run rover_bringup rover_web_node.py'
Restart=on-failure
RestartSec=3
# rover_web_node stops the ROS stack on shutdown; give it time
TimeoutStopSec=40

[Install]
WantedBy=multi-user.target
EOF

if [ "$allow_power" = 1 ]; then
  tmp="$(mktemp)"
  echo "$USER_NAME ALL=(root) NOPASSWD: /usr/bin/systemctl reboot, /usr/bin/systemctl poweroff" > "$tmp"
  sudo visudo -cf "$tmp" >/dev/null || die "the sudoers rule did not validate"
  sudo install -m 0440 "$tmp" "$SUDOERS"
  rm -f "$tmp"
  echo "the page may now restart and shut down the Pi"
fi

sudo systemctl daemon-reload
sudo systemctl enable rover-web.service
sudo systemctl restart rover-web.service

echo
echo "rover-web.service is running. Open one of these from a laptop or phone:"
for ip in $(hostname -I); do echo "  http://$ip:8080"; done
echo "logs: journalctl -u rover-web -f"
