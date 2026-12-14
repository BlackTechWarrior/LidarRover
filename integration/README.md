# Rover trial: integration notes

**Start here to try it: [test-drive.md](test-drive.md).** Wiring the radar / ultrasonics / battery: [wiring.md](wiring.md).

This folder is the to-do list for the trial branch (`peter/trial`): what is already in the code,
what still needs hardware work, and how to finish each piece. One file per item; reopen any of them
later and pick up where it says.

The trial runs from `~/rover_trial` on the Pi. The team's setup in `~/lidar_rover`, `~/rover_gui`
and `~/camera_demo` is not touched, so you can always go back to it (see [trial-on-the-pi.md](trial-on-the-pi.md)).

## Status

| Item | Code | Hardware | Tested on the rover | Notes |
|---|---|---|---|---|
| One safety check for manual + auto (twist_mux + collision_monitor) | done | none needed | **not yet** | [safety-chain.md](safety-chain.md) |
| E-stop actually stops (latch, cancels goals, resume) | done | none needed | **not yet** | [safety-chain.md](safety-chain.md) |
| Real footprint (26 x 23 in) in Nav2 and on the GUI map | done | none needed | **not yet** | [safety-chain.md](safety-chain.md#footprint) |
| PS5 and web GUI no longer fight over `/joy` | done | none needed | **not yet** | [safety-chain.md](safety-chain.md#drive-sources) |
| GUI shows the rover where SLAM puts it (`/rover/pose`, not `/odom`) | done | none needed | **not yet** | |
| Map turns with the rover while driving from the page | done (setting, on by default) | none needed | **not yet** | |
| Camera: faster YOLO (NCNN), sees farther (416 px) | done | none needed | benchmarked | [camera.md](camera.md) |
| Camera started by the launch file (`camera:=c922`) | done | none needed | **not yet** | [camera.md](camera.md) |
| New GUI keeps the old one's camera, detections, vision guard, stats | done | none needed | **not yet** | [gui-parity.md](gui-parity.md) |
| One command start (`~/rover_trial/run.sh`) | done | none needed | **not yet** | [trial-on-the-pi.md](trial-on-the-pi.md) |
| Radar dots on the map | done (`radar:=true`) | **mount + plug in** | no | [radar.md](radar.md) |
| Battery voltage on the GUI | done (Pi + GUI + Due snippet) | **divider + sketch** | no | [battery.md](battery.md) |
| 2x HC-SR04 ultrasonics in the safety check | done (`ultrasonic:=true` + Due snippet) | **mount + wire + sketch** | no | [ultrasonic.md](ultrasonic.md) |
| Save / load maps, rover finds itself on a loaded map | done (parked pose + "set rover position") | none needed | **not yet** | [maps.md](maps.md) |
| Auto-heal: LiDAR-aware escape, goals re-sent, auto-map to the end + back to start, experience kept between runs | done (11/12, on by default; `autoheal:=false` to switch off) | none needed | **simulator only** | [autoheal.md](autoheal.md) |
| LiDAR self-filter (rover's own parts dropped from the scan) | done (11/12, `scan_filter:=false` to switch off) | none needed | **simulator only** | [autoheal.md](autoheal.md#5-lidar-self-filter-scan_filter_nodepy) |
| The stack on a laptop, no rover (`sim/`) | done (11/12) | none needed | n/a | [../sim/README.md](../sim/README.md) |
| SD card health | n/a | **clone to a new card** | n/a | [sd-card.md](sd-card.md) |

## Open questions

- **The main Arduino Due sketch** isn't in any repo. The battery/ultrasonic code is a header to add to it;
  check its pins first (it may already use NewPing, per the note in `firmware/headlights.h`).
- **Radar mounting:** facing forward at the front edge (assumed), or backward as a sentry? Height?
- **Ultrasonic angle:** two sensors in the front-centre mount, angled toward the front wheels; assumed
  30° out, 8 cm up. Measure and pass `ultrasonic_yaw_deg:=` (see [wiring.md](wiring.md)).
- **Where base_link is:** assumed the chassis centre, right under the LiDAR (you measured 13 in from
  the LiDAR to the front of a 26 in chassis). The old setup had the LiDAR 3 cm ahead of base_link.
