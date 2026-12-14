# New GUI vs the team's GUI: does it keep everything?

"Replace the GUI only once the new one keeps everything the current one does." Checklist, the team's
GUI (`~/rover_gui/index.html`, commit f4c9f4e) against the trial GUI (`rover_gui/index.html` here):

| Team GUI feature | Trial GUI | Status |
|---|---|---|
| SLAM map / global costmap toggle | layer button (L) | kept |
| Set goal by clicking the map | set goal (G) | kept |
| Start / stop explore | explore (E) | kept |
| Manual ⇄ Nav2 mode button | mode (M), now via `/rover/set_mode`; shows the rover's real mode | kept, fixed |
| E-STOP | stop (space), now actually latches the rover; hold to resume | kept, fixed |
| Virtual joystick | split pads or one stick, keyboard WASD, laptop gamepad | kept, more |
| Linear / angular velocity readout | top bar + stats sheet, plus command lag | kept |
| Live C922 video with YOLO boxes (:5000) | camera (C): same MJPEG stream | kept |
| Person detected badge + object list + fps | line under the video ("**person** · chair ×2 · 16.7 fps") | kept |
| Vision guard status | same line, when `vision_guard:=true` | kept (compact) |
| CPU / RAM / temp, per-core bars | stats sheet (I) | kept |
| htop-style process table + disk I/O tab | stats sheet tabs | kept |
| Plan path on the map | drawn | kept |

New in the trial GUI: rover drawn to scale where SLAM puts it, map turns with the rover while driving,
headlights, save/load maps, logs/start/stop (with rover-web.service), obstacle chip, battery chip,
radar dots, works on phones, demo mode (`?demo`).

To check by hand on the rover: start the team's setup and click through its GUI, then start the
trial and click through the same list (they can't run at the same time).
