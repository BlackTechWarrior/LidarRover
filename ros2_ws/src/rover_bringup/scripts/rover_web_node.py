#!/usr/bin/env python3
"""The rover's always-on web server.

It serves the web GUI (rover_gui/), starts and stops the ROS stack
(full_rover.launch.py) for it, and saves / loads maps. Installed as a
systemd service (ros2_ws/src/rover_bringup/systemd/install_rover_web.sh), it
runs from boot, so a browser can open http://<rover-ip>:8080 before ROS is up
and start everything from there. The page talks ROS through rosbridge
(port 9090), which comes up with the stack.

HTTP API, JSON both ways. POST bodies must be sent as application/json, which
a page on another site can't do without a CORS preflight this server refuses.
  GET  /api/status          stack state, saved options, host info
  POST /api/stack           {"action": "start" | "stop" | "restart"}
  POST /api/config          {"use_joy": bool, "camera": bool, "autostart": bool}
  GET  /api/logs?lines=N    the stack's last N lines of output
  POST /api/power           {"action": "reboot" | "shutdown"}

Map requests arrive on /rover/maps/cmd as JSON, {"op": "save" | "load" | "locate",
"name": "..."}. Each map lives in <maps_dir>/<name>/ as the slam_toolbox
pose graph (.posegraph/.data, so mapping can resume) plus a map_server image
(.pgm/.yaml). The list of saved maps and the result of the last request go
out on /rover/maps/state as JSON every 2 seconds and after each change.

full_rover.launch.py can also start this node (web:=true, the default) for
when the service isn't installed. That copy serves the page and maps but
leaves the stack alone (manage_stack:=false).
"""
import json
import math
import os
import re
import signal
import socket
import subprocess
import threading
import time
from collections import deque
from functools import partial
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, unquote, urlparse

import rclpy
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from geometry_msgs.msg import Pose2D, PoseStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from slam_toolbox.srv import DeserializePoseGraph, SaveMap, SerializePoseGraph
from std_msgs.msg import String

NAME_RE = re.compile(r'^[A-Za-z0-9_-]{1,40}$')
DOWNLOADABLE = ('.pgm', '.yaml', '.png')
DEFAULT_CONFIG = {'use_joy': True, 'camera': False, 'autostart': False}
LAUNCH_OPTIONS = ('use_joy', 'camera')


def package_installed(name):
    try:
        get_package_share_directory(name)
        return True
    except PackageNotFoundError:
        return False


def detect_device():
    """Which computer this is, so the page can label itself: kind is 'pi', 'jetson' or 'other'."""
    try:
        with open('/proc/device-tree/model') as f:
            model = f.read().strip('\x00\n ')
    except OSError:
        model = ''
    if 'Raspberry Pi' in model:
        kind = 'pi'
    elif 'Jetson' in model or os.path.exists('/etc/nv_tegra_release'):
        kind = 'jetson'
    else:
        kind = 'other'
    return {'kind': kind, 'model': model}


class Stack:
    """Runs full_rover.launch.py as a child process and keeps its output."""

    def __init__(self, logger, rosbridge_port):
        self.log = logger
        self.rosbridge_port = rosbridge_port
        self.lock = threading.Lock()
        self.proc = None
        self.stopping = False
        self.since = time.time()
        self.exit_code = None
        self.options = {}
        self.lines = deque(maxlen=2000)

    def alive(self):
        return self.proc is not None and self.proc.poll() is None

    def rosbridge_up(self):
        try:
            with socket.create_connection(('127.0.0.1', self.rosbridge_port), timeout=0.3):
                return True
        except OSError:
            return False

    def state(self):
        if self.alive():
            if self.stopping:
                return 'stopping'
            return 'running' if self.rosbridge_up() else 'starting'
        if self.exit_code not in (None, 0) and not self.stopping:
            return 'crashed'
        return 'stopped'

    def start(self, options):
        with self.lock:
            if self.alive():
                return False, 'the rover is already running'
            cmd = ['ros2', 'launch', 'rover_bringup', 'full_rover.launch.py',
                   *(f'{k}:={"true" if v else "false"}' for k, v in options.items()),
                   'web:=false', f'rosbridge_port:={self.rosbridge_port}']
            self.lines.append(f'$ {" ".join(cmd)}')
            env = dict(os.environ, PYTHONUNBUFFERED='1', RCUTILS_COLORIZED_OUTPUT='0')
            self.proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                         stdin=subprocess.DEVNULL, start_new_session=True,
                                         text=True, bufsize=1, env=env)
            self.stopping = False
            self.exit_code = None
            self.since = time.time()
            self.options = dict(options)
            threading.Thread(target=self._pump, args=(self.proc,), daemon=True).start()
        self.log.info(f'Started the rover stack ({", ".join(f"{k}={v}" for k, v in options.items())})')
        return True, 'starting the rover'

    def _pump(self, proc):
        for line in proc.stdout:
            self.lines.append(line.rstrip('\n'))
        code = proc.wait()
        with self.lock:
            if proc is self.proc:
                self.exit_code = code
                self.since = time.time()
                self.lines.append(f'[the rover stack exited with code {code}]')
                if self.stopping:
                    self.stopping = False
                    self.exit_code = 0

    def stop(self, wait=False):
        with self.lock:
            proc = self.proc
            if proc is None or proc.poll() is not None:
                return False, 'the rover is not running'
            self.stopping = True
        thread = threading.Thread(target=self._kill, args=(proc,), daemon=True)
        thread.start()
        if wait:
            thread.join()
        return True, 'stopping the rover'

    def _kill(self, proc):
        # ros2 launch shuts its nodes down cleanly on SIGINT; escalate if it hangs
        for sig, grace in ((signal.SIGINT, 15), (signal.SIGTERM, 5), (signal.SIGKILL, 2)):
            try:
                os.killpg(proc.pid, sig)
            except ProcessLookupError:
                return
            try:
                proc.wait(grace)
                return
            except subprocess.TimeoutExpired:
                self.lines.append(f'[still running, sending {sig.name}]')

    def restart(self, options):
        def run():
            self.stop(wait=True)
            self.start(options)
        threading.Thread(target=run, daemon=True).start()
        return True, 'restarting the rover'


class GuiHandler(SimpleHTTPRequestHandler):
    """Static files from the GUI folder, /maps/<name>/<file> downloads and /api."""

    def __init__(self, *args, web, **kwargs):
        self.web = web
        super().__init__(*args, **kwargs)

    def translate_path(self, path):
        parts = unquote(urlparse(path).path).split('/')
        if len(parts) == 4 and parts[1] == 'maps':
            name, filename = parts[2], parts[3]
            if NAME_RE.match(name) and filename.endswith(DOWNLOADABLE) and '/' not in filename and not filename.startswith('.'):
                return os.path.join(self.web.maps_dir, name, filename)
            return os.path.join(self.web.maps_dir, '.missing')
        return super().translate_path(path)

    def send_json(self, code, body):
        data = json.dumps(body).encode()
        self.send_response(code)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Content-Length', str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        url = urlparse(self.path)
        if url.path == '/api/status':
            return self.send_json(200, self.web.status())
        if url.path == '/api/logs':
            n = min(2000, max(1, int((parse_qs(url.query).get('lines') or ['300'])[0] or 300)))
            return self.send_json(200, {'lines': list(self.web.stack.lines)[-n:]})
        if url.path.startswith('/api/'):
            return self.send_json(404, {'ok': False, 'message': 'no such endpoint'})
        return super().do_GET()

    def do_POST(self):
        url = urlparse(self.path)
        if not url.path.startswith('/api/'):
            return self.send_json(404, {'ok': False, 'message': 'no such endpoint'})
        if self.headers.get('Content-Type', '').split(';')[0].strip() != 'application/json':
            return self.send_json(415, {'ok': False, 'message': 'send application/json'})
        length = int(self.headers.get('Content-Length') or 0)
        if length > 4096:
            return self.send_json(413, {'ok': False, 'message': 'request too large'})
        try:
            body = json.loads(self.rfile.read(length) or b'{}')
        except ValueError:
            return self.send_json(400, {'ok': False, 'message': 'not JSON'})
        ok, message = self.web.handle_api(url.path, body if isinstance(body, dict) else {})
        self.send_json(200 if ok else 409, {'ok': ok, 'message': message, 'status': self.web.status()})

    def end_headers(self):
        self.send_header('Cache-Control', 'no-cache')
        super().end_headers()

    def log_message(self, fmt, *args):
        self.web.get_logger().debug(fmt % args)


class RoverWebNode(Node):
    def __init__(self):
        super().__init__('rover_web_node')
        self.declare_parameter('port', 8080)
        self.declare_parameter('gui_dir', '')
        self.declare_parameter('maps_dir', os.path.expanduser('~/maps'))
        self.declare_parameter('manage_stack', True)
        self.declare_parameter('rosbridge_port', 9090)
        self.declare_parameter('config_file', os.path.expanduser('~/.config/rover_web.json'))

        self.port = self.get_parameter('port').value
        self.gui_dir = self.get_parameter('gui_dir').value or os.path.join(
            get_package_share_directory('rover_bringup'), 'rover_gui')
        self.maps_dir = os.path.expanduser(self.get_parameter('maps_dir').value)
        self.manage_stack = self.get_parameter('manage_stack').value
        self.config_file = os.path.expanduser(self.get_parameter('config_file').value)
        os.makedirs(self.maps_dir, exist_ok=True)
        self.device = detect_device()
        self.camera_driver = package_installed('realsense2_camera')
        # the camera starts with the stack wherever its driver is installed, until the page says otherwise
        self.defaults = dict(DEFAULT_CONFIG, camera=self.camera_driver)
        self.config = self.load_config()
        self.stack = Stack(self.get_logger(), self.get_parameter('rosbridge_port').value)
        self._cached = {}

        if not self.start_http():
            return  # another copy already serves the page and handles maps

        self.state_pub = self.create_publisher(String, '/rover/maps/state', 10)
        self.create_subscription(String, '/rover/maps/cmd', self.on_cmd, 10)
        # where the rover is on the map right now (rover_master_node), saved with each map so a
        # later load can start from the spot the rover was parked at
        self.map_pose = None
        self.create_subscription(PoseStamped, '/rover/pose', self.on_pose, 10)
        self.save_cli = self.create_client(SaveMap, '/slam_toolbox/save_map')
        self.serialize_cli = self.create_client(SerializePoseGraph, '/slam_toolbox/serialize_map')
        self.deserialize_cli = self.create_client(DeserializePoseGraph, '/slam_toolbox/deserialize_map')
        self.busy = False
        self.last = None
        self.create_timer(2.0, self.publish_state)

        if self.manage_stack and self.config['autostart']:
            self.stack.start(self.launch_options())

    # ---------- config and status ----------

    def load_config(self):
        try:
            with open(self.config_file) as f:
                saved = json.load(f)
            return {k: bool(saved.get(k, v)) for k, v in self.defaults.items()}
        except (OSError, ValueError):
            return dict(self.defaults)

    def launch_options(self):
        options = {k: self.config[k] for k in LAUNCH_OPTIONS}
        options['camera'] = options['camera'] and self.camera_driver
        return options

    def save_config(self):
        os.makedirs(os.path.dirname(self.config_file), exist_ok=True)
        with open(self.config_file, 'w') as f:
            json.dump(self.config, f, indent=2)

    def cached(self, key, seconds, fn):
        value, at = self._cached.get(key, (None, 0))
        if time.time() - at > seconds:
            value = fn()
            self._cached[key] = (value, time.time())
        return value

    def ips(self):
        try:
            return subprocess.run(['hostname', '-I'], capture_output=True, text=True, timeout=2).stdout.split()
        except (OSError, subprocess.TimeoutExpired):
            return []

    def status(self):
        ips = self.cached('ips', 30, self.ips)
        try:
            with open('/proc/uptime') as f:
                uptime = float(f.read().split()[0])
        except OSError:
            uptime = None
        return {
            'manage_stack': self.manage_stack,
            'stack': {
                'state': self.stack.state() if self.manage_stack else 'external',
                'since': self.stack.since,
                'exit_code': self.stack.exit_code,
                'options': self.stack.options,
            },
            'config': self.config,
            'host': {'name': socket.gethostname(), 'ips': ips, 'uptime': uptime},
            'device': self.device,
            'ros_distro': os.environ.get('ROS_DISTRO', ''),
            'camera_driver': self.camera_driver,
            'can_power': self.cached('can_power', 60, self.can_power),
            'now': time.time(),
        }

    def can_power(self):
        # the installer's --allow-power adds a sudoers rule for exactly these two commands
        try:
            return subprocess.run(['sudo', '-n', '-l', '/usr/bin/systemctl', 'reboot'],
                                  capture_output=True, timeout=3).returncode == 0
        except (OSError, subprocess.TimeoutExpired):
            return False

    def handle_api(self, path, body):
        if path == '/api/config':
            for key in DEFAULT_CONFIG:
                if key in body:
                    self.config[key] = bool(body[key])
            try:
                self.save_config()
            except OSError as e:
                return False, f'could not save settings: {e}'
            return True, 'saved'
        if path == '/api/stack':
            if not self.manage_stack:
                return False, 'this copy was started by the launch file, so it cannot start or stop the rover'
            action = body.get('action')
            if action == 'start':
                return self.stack.start(self.launch_options())
            if action == 'stop':
                return self.stack.stop()
            if action == 'restart':
                return self.stack.restart(self.launch_options())
            return False, 'unknown action'
        if path == '/api/power':
            action = {'reboot': 'reboot', 'shutdown': 'poweroff'}.get(body.get('action'))
            if not action:
                return False, 'unknown action'
            if not self.can_power():
                return False, 'not allowed: run install_rover_web.sh --allow-power on the rover'
            self.stack.stop(wait=True)
            subprocess.Popen(['sudo', '-n', '/usr/bin/systemctl', action])
            return True, 'restarting the Pi' if action == 'reboot' else 'shutting the Pi down'
        return False, 'no such endpoint'

    # ---------- HTTP ----------

    def start_http(self):
        if not os.path.isfile(os.path.join(self.gui_dir, 'index.html')):
            self.get_logger().error(f'No index.html in {self.gui_dir}; set the gui_dir parameter')
        handler = partial(GuiHandler, directory=self.gui_dir, web=self)
        try:
            server = ThreadingHTTPServer(('0.0.0.0', self.port), handler)
        except OSError as e:
            self.get_logger().warn(f'Port {self.port} is taken ({e}). Is rover-web.service already running? '
                                   'Not serving the page from this copy.')
            return False
        server.daemon_threads = True
        threading.Thread(target=server.serve_forever, daemon=True).start()
        self.get_logger().info(f'Web GUI on http://0.0.0.0:{self.port} (serving {self.gui_dir})')
        return True

    # ---------- maps ----------

    def list_maps(self):
        maps = []
        for name in sorted(os.listdir(self.maps_dir)):
            folder = os.path.join(self.maps_dir, name)
            graph = os.path.join(folder, f'{name}.posegraph')
            if NAME_RE.match(name) and os.path.isfile(graph):
                files = sorted(f for f in os.listdir(folder) if f.endswith(DOWNLOADABLE))
                maps.append({'name': name, 'saved': os.path.getmtime(graph), 'files': files,
                             'parked': os.path.isfile(os.path.join(folder, 'pose.json'))})
        maps.sort(key=lambda m: m['saved'], reverse=True)
        return maps

    def publish_state(self):
        try:
            maps = self.list_maps()
        except OSError as e:
            self.get_logger().warn(f'Could not list {self.maps_dir}: {e}')
            maps = []
        msg = String()
        msg.data = json.dumps({'maps': maps, 'busy': self.busy, 'last': self.last})
        self.state_pub.publish(msg)

    def finish(self, op, name, ok, message):
        self.busy = False
        self.last = {'op': op, 'name': name, 'ok': ok, 'message': message, 'at': time.time()}
        if op in ('load', 'locate') and ok:
            # where the rover was parked when the map was saved: rover_autonomy_node drives there
            # to prove the loaded map works, when the rover was put somewhere else
            try:
                with open(os.path.join(self.maps_dir, name, 'pose.json')) as f:
                    p = json.load(f)
                self.last['parked'] = [float(p['x']), float(p['y']), float(p['yaw'])]
            except (OSError, ValueError, KeyError, TypeError):
                pass
        (self.get_logger().info if ok else self.get_logger().warn)(message)
        self.publish_state()

    def on_cmd(self, msg):
        try:
            cmd = json.loads(msg.data)
            op, name = cmd.get('op'), cmd.get('name', '')
        except (ValueError, AttributeError):
            self.get_logger().warn(f'Ignoring map command: {msg.data!r}')
            return
        if self.busy:
            self.finish(op, name, False, 'busy with the last map request, try again in a moment')
            return
        if not NAME_RE.match(name or ''):
            self.finish(op, name, False, 'map names use letters, numbers, - and _ only (max 40)')
            return
        if op == 'save':
            self.save(name)
        elif op == 'load':
            self.load(name)
        elif op == 'locate':
            # "the rover is here": reload the map with the rover at the pose clicked on it
            try:
                pose = (float(cmd['x']), float(cmd['y']), float(cmd['yaw']))
            except (KeyError, TypeError, ValueError):
                self.finish(op, name, False, 'locate needs x, y and yaw')
                return
            self.load(name, pose, op='locate')

    def on_pose(self, msg):
        q = msg.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.map_pose = (msg.pose.position.x, msg.pose.position.y, yaw)

    def ready(self, client, op, name):
        if client.service_is_ready():
            return True
        self.finish(op, name, False, f'{client.srv_name} is not available. Is slam_toolbox running?')
        return False

    def save(self, name):
        if not self.ready(self.serialize_cli, 'save', name):
            return
        self.busy = True
        folder = os.path.join(self.maps_dir, name)
        os.makedirs(folder, exist_ok=True)
        base = os.path.join(folder, name)

        # where the rover is parked, so a load from this same spot needs no clicks
        if self.map_pose is not None:
            x, y, yaw = self.map_pose
            try:
                with open(os.path.join(folder, 'pose.json'), 'w') as f:
                    json.dump({'x': x, 'y': y, 'yaw': yaw, 'saved': time.time()}, f)
            except OSError as e:
                self.get_logger().warn(f'Could not save the rover pose with {name}: {e}')

        req = SerializePoseGraph.Request()
        req.filename = base
        future = self.serialize_cli.call_async(req)
        future.add_done_callback(lambda f: self.after_serialize(f, name, base))

    def after_serialize(self, future, name, base):
        res = future.result()
        if res is None or res.result != SerializePoseGraph.Response.RESULT_SUCCESS:
            self.finish('save', name, False, f'slam_toolbox could not write the pose graph for {name}')
            return
        if not self.save_cli.service_is_ready():
            self.finish('save', name, True, f'saved {name} (no map image: save_map is not available)')
            return
        req = SaveMap.Request()
        req.name.data = base
        self.save_cli.call_async(req).add_done_callback(lambda f: self.after_save_image(f, name))

    def after_save_image(self, future, name):
        res = future.result()
        if res is None or res.result != SaveMap.Response.RESULT_SUCCESS:
            self.finish('save', name, True, f'saved {name} (the map image failed; mapping can still resume)')
        else:
            self.finish('save', name, True, f'saved {name}')

    def load(self, name, pose=None, op='load'):
        """Bring a saved map back and tell slam_toolbox where the rover is on it. SLAM can't find the
        rover on a map from nothing (it isn't GPS), but from a rough guess its scan matching snaps to
        the exact spot within a few scans. The guess, best first:
          - pose: clicked on the map in the GUI ("the rover is here"),
          - where the rover was parked when the map was saved (pose.json),
          - where the map was started (maps saved before pose.json existed)."""
        folder = os.path.join(self.maps_dir, name)
        base = os.path.join(folder, name)
        if not os.path.isfile(f'{base}.posegraph'):
            self.finish(op, name, False, f'no saved map called {name}')
            return
        if not self.ready(self.deserialize_cli, op, name):
            return
        how = 'at the spot you set'
        if pose is None:
            try:
                with open(os.path.join(folder, 'pose.json')) as f:
                    p = json.load(f)
                pose = (float(p['x']), float(p['y']), float(p['yaw']))
                how = 'where the rover was parked when it was saved'
            except (OSError, ValueError, KeyError, TypeError):
                how = 'where the map was started'
        self.busy = True
        req = DeserializePoseGraph.Request()
        req.filename = base
        if pose is None:
            req.match_type = DeserializePoseGraph.Request.START_AT_FIRST_NODE
            req.initial_pose = Pose2D()
        else:
            req.match_type = DeserializePoseGraph.Request.START_AT_GIVEN_POSE
            req.initial_pose = Pose2D(x=pose[0], y=pose[1], theta=pose[2])
        future = self.deserialize_cli.call_async(req)
        future.add_done_callback(
            lambda f: self.finish(op, name, f.result() is not None,
                                  f'loaded {name}, rover placed {how}' if f.result() is not None
                                  else f'slam_toolbox could not load {name}'))


def main():
    rclpy.init()
    node = RoverWebNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        # Ctrl-C, or systemd stopping the service (rclpy turns SIGTERM into a shutdown)
        pass
    finally:
        node.stack.stop(wait=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
