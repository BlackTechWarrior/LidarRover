# Camera (Logitech C922 + YOLO)

## What changed

`ros2_ws/src/rover_bringup/scripts/yolo_camera_node.py` replaces `~/camera_demo/camera_stream_ros.py`
for the trial. Same outputs, so the old GUI works with it too:
`/camera/detections`, `/camera/person_detected`, `http://<pi>:5000/video_feed` and `/status`.

- **NCNN** instead of PyTorch on the CPU.
- **416 px** input instead of 256: a person covers ~1.6x more pixels, so they are found ~1.6x farther away.
- Camera read on its own thread: YOLO always gets the newest frame, no queue lag.
- Boxes drawn and JPEG-encoded only while someone watches the video.
- Started by the launch file: `camera:=c922` (run.sh does this). No separate terminal.

## Measured on the Pi 5 (2026-11-11, YOLO only, 60 frames)

| model | input | fps |
|---|---|---|
| PyTorch (old) | 256 | 15.6 |
| PyTorch | 416 | 6.4 |
| NCNN | 256 | 30.2 (camera's max) |
| NCNN | 320 | 27.0 |
| **NCNN (trial default)** | **416** | **16.7** |

Want more speed than range? `run.sh yolo_imgsz:=320` (needs the 320 export, below).

## Files on the Pi

- `~/rover_trial/models/yolo26n.pt` + `yolo26n_ncnn_model/` (416 export). The node uses the NCNN
  folder automatically when it sits next to the `.pt`.
- `~/rover_trial/pydeps/` holds `ncnn`/`pnnx` (84 MB), outside the team's `~/yolo-env`, which is untouched.
- Other sizes: `~/rover_trial/bench/m256`, `m320`, `m416`.

Re-export (e.g. a new model or size):
```bash
cd ~/rover_trial/models
PYTHONPATH=~/rover_trial/pydeps YOLO_AUTOINSTALL=false ~/yolo-env/bin/python3 \
  ~/rover_trial/LidarRover/ros2_ws/src/rover_bringup/scripts/yolo_camera_node.py --model yolo26n.pt --imgsz 416 --export
```
Benchmark: same command with `--bench 60` instead of `--export`.

## With the whole stack running (dry run, 11/11)

Uncapped, YOLO took >300 % CPU and still dropped to ~11 fps once SLAM + Nav2 were up (2-4 fps while
they started), which also starves the safety check. So the trial runs it with `nice -n 10` and caps it
at **8 fps** (`--max-fps`, enough to spot people). 11/11 evening: nice 10 starved it (2-3 fps, 284 ms per frame next to SLAM + Nav2), so it now runs at normal priority with the cap.

## Still to check on the rover

- Detection distance: walk away from the camera and note where "person" drops out, at 256 vs 416.
- CPU while everything runs (SLAM + Nav2 + YOLO): system stats panel; if the SoC passes ~80 °C, use 320.

## Camera obstacles (`camera_obstacles:=true`, off by default; added 11/11)

YOLO can't measure distance, but on a flat floor the bottom edge of an object's box is where it
touches the floor, and with the camera's height (9 in = 0.229 m) and position (front edge, centred)
that gives a distance. Those floor points go to collision_monitor (`/camera/obstacles`, odom frame) and
are **remembered for 4 s**, because at 9 in the camera can't see the floor closer than ~50 cm past the
bumper: as the rover closes in, the base drops out of view but the remembered points still stop it.
The camera line in the GUI shows the estimate ("chair 0.9 m"), which is how to check it: put a chair
1.0 m from the bumper and read the number; if it's off, the tilt is wrong: `camera_pitch_deg:=` (+ = down).

Limits: only objects YOLO recognises (it did NOT recognise the office stool from floor level), flat
floor, as fast as YOLO. If the camera node dies while this is on, collision_monitor stops the rover
(a silent source = stop): safe, but restart. The ultrasonics are the main fix for low things.

## How the camera helps with obstacles (and what it can't do)

YOLO says *what* is in the picture, not *how far*. Stopping is done by the LiDAR (and the
ultrasonics once wired) through collision_monitor, which works for any object, not just ones YOLO
knows. The camera adds: `vision_guard:=true` (Nav2 won't drive while a person is in the middle of the
frame) and `person_advisor:=true` (Nav2 slows near people found by camera + LiDAR). Objects below the
LiDAR's 18 cm scan height need the ultrasonics: see [ultrasonic.md](ultrasonic.md).


## 11/12: "the camera wants 29 fps but we get 3-7"

Two different numbers:

- **camera fps** (~29): frames the C922 delivers.
- **detection fps** (3-7): how often YOLO looks at one. Capped at 8 on purpose; under SLAM + Nav2 it
  gets less. Each pass costs ~60 ms of every core it can get, so 29 a second would take two of the
  Pi's four cores, and the Pi already sits in the upper 80s. Obstacles 5 times a second are plenty
  at 0.4 m/s (8 cm between looks).

What made it *look* slow: the video was redrawn once per YOLO pass. Now the video is sent
separately at 12 fps (`--stream-fps`) from the newest frame with the latest boxes on top, only
while someone watches. And the camera is asked for 15 fps instead of 30 (`--cam-fps`), because
every frame is JPEG-decoded whether used or not. Net: smoother picture, less CPU. Not yet run on
the Pi.

Camera obstacles (`camera_obstacles:=true`) now need the same spot in 3 YOLO passes within 1.5 s at
confidence >= 0.5, and are remembered 3 s (was: one pass, 4 s). `/status` shows
`obstacles_unconfirmed`.
