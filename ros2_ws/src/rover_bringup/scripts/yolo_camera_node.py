#!/usr/bin/env python3
"""Logitech C922 + YOLO: detections to ROS, annotated video over HTTP.

Same outputs as camera_demo/camera_stream_ros.py, so either GUI works with it:
    /camera/detections       vision_msgs/Detection2DArray (pixel boxes in a 640x480 frame)
    /camera/person_detected  std_msgs/Bool
    http://<rover>:5000/video_feed   MJPEG with boxes drawn
    http://<rover>:5000/status       JSON: camera_online, person_detected, objects, fps

What makes it faster than the original:
  - NCNN instead of PyTorch on the Pi's CPU (usually 2-3x). Make the NCNN copy once with
        ~/yolo-env/bin/python3 yolo_camera_node.py --export --imgsz 416
    and it is picked up automatically from then on (falls back to the .pt if it isn't there).
  - The camera is read on its own thread, so YOLO always gets the newest frame instead of
    one that waited in the driver's queue.
  - Boxes are drawn and JPEG-encoded only while someone is watching the video.
A bigger --imgsz (416 instead of the old 256) is what lets it find people farther away.

Two different "fps", often mixed up:
  camera fps     what the C922 delivers (~30 in good light). Costs little.
  detection fps  how often YOLO looks at a frame: 3-8 on the Pi next to SLAM and Nav2, capped by
                 --max-fps on purpose. Every YOLO pass takes ~60 ms of all the CPU it can get, so
                 30 a second would need two Pi cores for nothing: obstacles 5 times a second are
                 plenty at walking pace, and the cores are what keeps the rover's driving smooth.
The video you watch is smooth anyway: it is sent at --stream-fps from the newest camera frame with
the latest boxes drawn on top, not once per YOLO pass.

Runs in the yolo-env venv (ultralytics), started by full_rover.launch.py camera:=c922.
"""
import argparse
import os
import signal
import threading
import time
from urllib.parse import urlsplit

import cv2
from flask import Flask, Response, jsonify, request

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument('--model', default=os.path.expanduser('~/yolo26n.pt'))
ap.add_argument('--imgsz', type=int, default=416)
ap.add_argument('--conf', type=float, default=0.4)
ap.add_argument('--camera', type=int, default=0, help='V4L2 index of the C922')
ap.add_argument('--max-fps', type=float, default=10.0,
                help='run YOLO at most this often; the rest of the CPU stays with SLAM, Nav2 and the '
                     'safety check (0 = as fast as it goes)')
ap.add_argument('--port', type=int, default=5000)
ap.add_argument('--cam-fps', type=int, default=15,
                help='frames per second asked of the camera. 15, not 30: every frame is JPEG-decoded '
                     'whether anyone uses it or not, and nothing here needs more')
ap.add_argument('--stream-fps', type=float, default=12.0, help='video sent to viewers, frames per second')
ap.add_argument('--obstacle-hits', type=int, default=3,
                help='camera obstacles: an object must be seen in this many YOLO passes at about the same '
                     'spot (within 1.5 s) before the rover brakes for it. 1 = every single detection')
ap.add_argument('--obstacle-conf', type=float, default=0.5, help='camera obstacles: least confidence')
# Camera obstacles: where a detected object meets the floor, from the bottom of its box, the camera's
# height and tilt (flat floor). Published as points for collision_monitor, remembered for a few seconds
# so the rover still stops after the object's base has dropped out of view (the camera can't see the
# floor closer than ~20 cm past the bumper).
ap.add_argument('--obstacles', default='false', help='publish /camera/obstacles (true/false)')
ap.add_argument('--cam-x', type=float, default=0.31, help='camera position ahead of base_link (m); front edge')
ap.add_argument('--cam-height', type=float, default=0.229, help='lens height above the floor (m); 9 in')
ap.add_argument('--cam-pitch-deg', type=float, default=0.0, help='tilt, + = pointing down')
ap.add_argument('--hfov-deg', type=float, default=62.0, help='horizontal field of view at 640x480')
ap.add_argument('--memory-sec', type=float, default=3.0, help='how long a seen obstacle is remembered')
ap.add_argument('--max-range', type=float, default=3.0, help='ignore floor points farther than this (m)')
ap.add_argument('--export', action='store_true', help='make the NCNN copy of --model at --imgsz, then exit')
ap.add_argument('--bench', type=int, default=0, metavar='N',
                help='no ROS or web: time N frames from the camera and print the average fps')
args, _ros_args = ap.parse_known_args()


def ncnn_dir(model_path):
    stem, _ = os.path.splitext(model_path)
    return f'{stem}_ncnn_model'


def load_model():
    from ultralytics import YOLO
    if args.export:
        out = YOLO(args.model).export(format='ncnn', imgsz=args.imgsz)
        print(f'NCNN model written to {out}')
        raise SystemExit(0)
    ncnn = ncnn_dir(args.model)
    if args.model.endswith('.pt') and os.path.isdir(ncnn):
        print(f'Using NCNN model {ncnn}')
        return YOLO(ncnn, task='detect')
    print(f'Using {args.model} (PyTorch). For ~2-3x speed run once: {__file__} --export --imgsz {args.imgsz}')
    return YOLO(args.model)


class Camera:
    """Reads frames on a thread and keeps only the newest."""

    def __init__(self, index):
        self.cap = cv2.VideoCapture(index, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            raise SystemExit(f'ERROR: camera {index} unavailable')
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        self.cap.set(cv2.CAP_PROP_FPS, args.cam_fps)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self.cond = threading.Condition()
        self.frame = None
        self.seq = 0
        self.ok = True
        self.fps = 0.0  # what the camera itself delivers (drops in low light: longer exposures)
        self._last = None
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        while self.ok:
            ok, frame = self.cap.read()
            with self.cond:
                if not ok:
                    self.ok = False
                else:
                    self.frame = frame
                    self.seq += 1
                    now = time.perf_counter()
                    if self._last is not None:
                        inst = 1.0 / max(now - self._last, 1e-3)
                        self.fps = inst if not self.fps else 0.9 * self.fps + 0.1 * inst
                    self._last = now
                self.cond.notify_all()

    def next(self, after_seq):
        """The newest frame newer than after_seq (waits for one)."""
        with self.cond:
            self.cond.wait_for(lambda: self.seq != after_seq or not self.ok, timeout=2.0)
            if not self.ok:
                raise SystemExit('Camera frame capture failed')
            return self.seq, self.frame

    def close(self):
        self.ok = False
        self.cap.release()


def bench(model, cam):
    seq, frame = cam.next(-1)
    model.predict(frame, imgsz=args.imgsz, conf=args.conf, verbose=False)  # warm-up
    t0 = time.perf_counter()
    for _ in range(args.bench):
        seq, frame = cam.next(seq)
        model.predict(frame, imgsz=args.imgsz, conf=args.conf, verbose=False)
    dt = time.perf_counter() - t0
    print(f'{args.bench} frames at imgsz {args.imgsz}: {args.bench / dt:.1f} fps ({1000 * dt / args.bench:.0f} ms/frame)')


# ---------------------------------------------------------------- floor geometry

# things that stand on the floor; anything else (tv, clock, kite...) isn't an obstacle at its box bottom
FLOOR_CLASSES = {'person', 'chair', 'couch', 'bed', 'dining table', 'bench', 'potted plant', 'suitcase',
                 'backpack', 'handbag', 'dog', 'cat', 'toilet', 'refrigerator', 'oven', 'bicycle',
                 'motorcycle', 'fire hydrant', 'stop sign', 'sports ball', 'skateboard', 'umbrella',
                 'vase', 'bottle', 'cup', 'teddy bear', 'microwave', 'sink'}


class FloorProjector:
    """Pixel -> point on the floor in base_link (x forward, y left), assuming a flat floor."""

    def __init__(self, width, height):
        import math
        self.m = math
        self.cx, self.cy = width / 2.0, height / 2.0
        self.f = (width / 2.0) / math.tan(math.radians(args.hfov_deg) / 2.0)  # square pixels
        self.pitch = math.radians(args.cam_pitch_deg)

    def ground(self, u, v):
        m = self.m
        # ray in the camera's frame: x forward, y left, z up
        dx, dy, dz = 1.0, -(u - self.cx) / self.f, -(v - self.cy) / self.f
        # tilt down by pitch (rotate about the y axis)
        c, s = m.cos(self.pitch), m.sin(self.pitch)
        dx, dz = c * dx + s * dz, -s * dx + c * dz
        if dz >= -1e-6:
            return None  # at or above the horizon: never meets the floor
        t = args.cam_height / -dz
        x, y = args.cam_x + t * dx, t * dy
        if m.hypot(x - args.cam_x, y) > args.max_range:
            return None
        return x, y


class ObstacleMemory:
    """Floor points kept in the odom frame for memory-sec, published at 10 Hz as a PointCloud2."""

    def __init__(self, node):
        import tf2_ros
        from sensor_msgs.msg import PointCloud2
        self.node = node
        self.buffer = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buffer, node)
        self.pub = node.create_publisher(PointCloud2, '/camera/obstacles', 10)
        self.points = []  # (x_odom, y_odom, t_seen)
        self.maybe = []   # (x_odom, y_odom, t_seen): seen, not yet often enough to count
        self.rejected = 0
        self.no_lidar = 0
        self.scan = None
        self.scan_at = 0.0
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import LaserScan
        node.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)

    def on_scan(self, msg):
        self.scan, self.scan_at = msg, time.monotonic()

    def lidar_sees(self, x, y, reach=0.5):
        """Is there a LiDAR return within `reach` of (x, y) in base_link? A person standing there
        has legs in the LiDAR's slice; a "person" YOLO found in a poster or a reflection doesn't.
        No fresh scan -> True (can't check, so don't throw the detection away)."""
        import math
        scan = self.scan
        if scan is None or time.monotonic() - self.scan_at > 1.0:
            return True
        dist, bearing = math.hypot(x, y), math.atan2(y, x)
        half = math.asin(min(1.0, reach / max(dist, reach)))
        i0 = int((bearing - half - scan.angle_min) / scan.angle_increment)
        i1 = int((bearing + half - scan.angle_min) / scan.angle_increment) + 1
        n = len(scan.ranges)
        hits = 0
        for i in range(i0, i1 + 1):
            if abs(scan.ranges[i % n] - dist) < reach:
                hits += 1
                if hits >= 2:
                    return True
        return False
        self.lock = threading.Lock()
        node.create_timer(0.1, self.publish)

    def _base_to_odom(self):
        import math
        from rclpy.time import Time
        tf = self.buffer.lookup_transform('odom', 'base_link', Time())
        q = tf.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return tf.transform.translation.x, tf.transform.translation.y, math.cos(yaw), math.sin(yaw)

    def add(self, base_points, tall=False):
        # tall things (people) reach up into the LiDAR's slice, so the LiDAR must agree; low things
        # (a bag, a ball) are exactly what the LiDAR misses, so for those the camera stands alone
        if tall:
            bx, by = base_points[len(base_points) // 2]
            if not self.lidar_sees(bx, by):
                self.no_lidar += 1
                return
        try:
            tx, ty, c, s = self._base_to_odom()
        except Exception:
            return  # no odometry yet
        now = time.monotonic()
        odom = [(tx + c * x - s * y, ty + s * x + c * y) for x, y in base_points]
        mx, my = odom[len(odom) // 2]
        with self.lock:
            # one YOLO pass is not proof: a false "person" for a single frame used to stop the
            # rover for 4 s. The same spot has to come up in several passes.
            self.maybe = [m for m in self.maybe if now - m[2] < 1.5]
            before = sum(1 for x, y, _ in self.maybe if abs(x - mx) < 0.35 and abs(y - my) < 0.35)
            self.maybe.append((mx, my, now))
            if before + 1 < args.obstacle_hits:
                self.rejected += 1
                return
            for x, y in odom:
                self.points.append((x, y, now))

    def publish(self):
        from sensor_msgs_py import point_cloud2
        from std_msgs.msg import Header
        now = time.monotonic()
        with self.lock:
            self.points = [p for p in self.points if now - p[2] < args.memory_sec][-400:]
            pts = [(x, y, 0.05) for x, y, _ in self.points]
        header = Header()
        header.stamp = self.node.get_clock().now().to_msg()
        header.frame_id = 'odom'
        # published even when empty: collision_monitor stops the rover if a source goes quiet
        self.pub.publish(point_cloud2.create_cloud_xyz32(header, pts))


# ---------------------------------------------------------------- web side

app = Flask(__name__)
state_lock = threading.Condition()
latest_jpeg = None
jpeg_seq = 0
latest_status = {'camera_online': False, 'person_detected': None, 'objects': [], 'fps': 0.0}
last_update = 0.0
viewers = 0
stop_event = threading.Event()
latest_boxes = []   # (class, confidence, [x1, y1, x2, y2]) from the last YOLO pass


def stream_loop(cam):
    """The video for viewers: newest camera frame + the latest boxes, at --stream-fps, and only
    while someone is watching. Separate from YOLO, so the picture is smooth at any detection rate."""
    global latest_jpeg, jpeg_seq
    seq = -1
    period = 1.0 / max(args.stream_fps, 1.0)
    while not stop_event.is_set():
        t0 = time.perf_counter()
        if not viewers:
            stop_event.wait(0.2)
            continue
        try:
            seq, frame = cam.next(seq)
        except SystemExit:
            break
        frame = frame.copy()
        with state_lock:
            boxes = list(latest_boxes)
            det_fps = latest_status.get('fps', 0.0)
        for name, conf, (x1, y1, x2, y2) in boxes:
            colour = (60, 60, 255) if name == 'person' else (80, 220, 80)
            cv2.rectangle(frame, (int(x1), int(y1)), (int(x2), int(y2)), colour, 2)
            cv2.putText(frame, f'{name} {conf:.2f}', (int(x1), max(14, int(y1) - 6)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, colour, 2)
        cv2.putText(frame, f'detect {det_fps:.0f}/s  camera {cam.fps:.0f}/s', (10, 22),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0), 2)
        ok, buf = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if ok:
            with state_lock:
                latest_jpeg = buf.tobytes()
                jpeg_seq += 1
                state_lock.notify_all()
        stop_event.wait(max(0.0, period - (time.perf_counter() - t0)))


@app.after_request
def allow_dashboard_to_read_camera_status(response):
    # the GUI page is served from :8080 on the same host
    if request.path == '/status':
        origin = request.headers.get('Origin', '')
        try:
            source = urlsplit(origin)
            api_host = request.host.split(':')[0].lower()
            if source.scheme == 'http' and source.hostname == api_host and source.port == 8080:
                response.headers['Access-Control-Allow-Origin'] = origin
                response.headers['Vary'] = 'Origin'
        except ValueError:
            pass
    return response


@app.route('/')
def index():
    return ('<html><body style="background:#111827;color:white;text-align:center;">'
            '<h2>MavSentry Object Detection</h2>'
            '<img src="/video_feed" style="width:90%;max-width:900px;"></body></html>')


@app.route('/video_feed')
def video_feed():
    def frames():
        global viewers
        with state_lock:
            viewers += 1
        try:
            seen = -1
            while not stop_event.is_set():
                with state_lock:
                    state_lock.wait_for(lambda: jpeg_seq != seen or stop_event.is_set(), timeout=2.0)
                    if latest_jpeg is None or jpeg_seq == seen:
                        continue
                    data, seen = latest_jpeg, jpeg_seq
                yield b'--frame\r\nContent-Type: image/jpeg\r\n\r\n' + data + b'\r\n'
        finally:
            with state_lock:
                viewers -= 1
    return Response(frames(), mimetype='multipart/x-mixed-replace; boundary=frame')


@app.route('/status')
def status():
    with state_lock:
        data = dict(latest_status)
        data['objects'] = list(latest_status['objects'])
        online = time.monotonic() - last_update < 2.0
    data['camera_online'] = online
    if not online:
        data.update(person_detected=None, objects=[], fps=0.0)
    return jsonify(data)


# ---------------------------------------------------------------- detection loop

def detect_loop(model, cam, node):
    global latest_status, last_update
    from std_msgs.msg import Bool
    from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose
    det_pub = node.create_publisher(Detection2DArray, '/camera/detections', 10)
    person_pub = node.create_publisher(Bool, '/camera/person_detected', 10)
    seq = -1
    fps = 0.0
    prev = time.perf_counter()
    use_obstacles = str(args.obstacles).lower() == 'true'
    memory = ObstacleMemory(node) if use_obstacles else None
    projector = None
    min_period = 1.0 / args.max_fps if args.max_fps > 0 else 0.0
    while not stop_event.is_set():
        wait = min_period - (time.perf_counter() - prev)
        if wait > 0:
            stop_event.wait(wait)
        try:
            seq, frame = cam.next(seq)
        except SystemExit as e:  # camera unplugged
            print(e)
            break
        t_inf = time.perf_counter()
        result = model.predict(frame, imgsz=args.imgsz, conf=args.conf, verbose=False)[0]
        infer_ms = 1000 * (time.perf_counter() - t_inf)

        msg = Detection2DArray()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.header.frame_id = 'logitech_c922'
        objects = []
        person = False
        for box in result.boxes:
            name = result.names[int(box.cls[0])]
            conf = float(box.conf[0])
            x1, y1, x2, y2 = (float(v) for v in box.xyxy[0].tolist())
            d = Detection2D()
            d.header = msg.header
            h = ObjectHypothesisWithPose()
            h.hypothesis.class_id = str(name)
            h.hypothesis.score = conf
            d.results.append(h)
            d.bbox.center.position.x = (x1 + x2) / 2
            d.bbox.center.position.y = (y1 + y2) / 2
            d.bbox.size_x = x2 - x1
            d.bbox.size_y = y2 - y1
            msg.detections.append(d)
            obj = {'class': name, 'confidence': round(conf, 3), 'bbox': [x1, y1, x2, y2]}
            if name in FLOOR_CLASSES:
                if projector is None:
                    projector = FloorProjector(frame.shape[1], frame.shape[0])
                # where it meets the floor: three points along the bottom edge of the box
                feet = [projector.ground(u, y2) for u in (x1, (x1 + x2) / 2, x2)]
                feet = [p for p in feet if p is not None]
                if feet:
                    mid = feet[len(feet) // 2]
                    obj['dist_m'] = round(max(0.0, mid[0] - 0.33), 2)  # past the front bumper
                    if memory is not None and conf >= args.obstacle_conf:
                        memory.add(feet, tall=name in ('person', 'refrigerator', 'couch', 'bed', 'dining table'))
            objects.append(obj)
            person = person or name == 'person'
        try:
            det_pub.publish(msg)
            person_pub.publish(Bool(data=person))
        except Exception:  # ROS shut down underneath us
            break

        now = time.perf_counter()
        fps = 0.8 * fps + 0.2 / max(now - prev, 1e-3) if fps else 1.0 / max(now - prev, 1e-3)
        prev = now

        with state_lock:
            latest_boxes[:] = [(o['class'], o['confidence'], o['bbox']) for o in objects]
            latest_status = {'camera_online': True, 'person_detected': person,
                             'objects': objects, 'fps': round(fps, 1),
                             'camera_fps': round(cam.fps, 1), 'infer_ms': round(infer_ms),
                             'obstacles_unconfirmed': memory.rejected if memory is not None else 0,
                             'obstacles_no_lidar': memory.no_lidar if memory is not None else 0}
            last_update = time.monotonic()
            state_lock.notify_all()


def main():
    model = load_model()
    cam = Camera(args.camera)
    if args.bench:
        try:
            bench(model, cam)
        finally:
            cam.close()
        return

    import rclpy
    from rclpy.signals import SignalHandlerOptions
    # Ctrl-C and ros2 launch's SIGINT/SIGTERM stop Flask, so the finally below runs. Set explicitly:
    # a process started in the background by a script inherits SIGINT as *ignored*, and rclpy's own
    # handler would only shut ROS down and leave the web server running.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)

    def on_signal(signum, frame):
        stop_event.set()
        raise KeyboardInterrupt
    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)
    node = rclpy.create_node('mavsentry_camera_detector')
    from rclpy.executors import SingleThreadedExecutor
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()  # TF + obstacle publishing
    worker = threading.Thread(target=detect_loop, args=(model, cam, node), daemon=True)
    worker.start()
    threading.Thread(target=stream_loop, args=(cam,), daemon=True).start()
    try:
        app.run(host='0.0.0.0', port=args.port, threaded=True, debug=False)
    except KeyboardInterrupt:
        pass
    finally:
        stop_event.set()
        with state_lock:
            state_lock.notify_all()
        worker.join(timeout=5)
        cam.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
