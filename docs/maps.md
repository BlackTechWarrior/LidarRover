# Saving and loading maps

## What's there now

GUI → map icon (top bar, or `P`) → name → **save**; the saved list has **load** and **download**.
`rover_web_node` does the work through slam_toolbox:

- **save** = `serialize_map` (the full pose graph: every scan and where it was taken, so mapping can
  carry on later) + `save_map` (a plain `.pgm` image + `.yaml`, what map_server / other tools read).
  Stored in `~/maps/<name>/`.
- **load** = `deserialize_map` with `START_AT_FIRST_NODE`: slam_toolbox drops its current map, brings
  back the saved one, and assumes **the rover is standing where that map was started, facing the
  same way**. Mapping continues from there and the new scans extend the old map.

## Why it matters (the demo story)

Without saving, every power-up starts with a blank map, so the rover has to drive around (or explore)
before it can navigate anywhere. With a saved map:

1. **Map once, use many times.** Explore the demo room before the judges arrive, save "room208".
2. **Instant navigation after a restart.** Load "room208" and you can click a goal on the far side of
   the room right away: Nav2 plans through areas the rover hasn't seen since it powered on.
3. **Repeatable missions.** Same map means the same coordinates, so "go to the door", "patrol these
   three points" mean the same place every run (good for a sentry demo with the radar: park at a
   known spot on the saved map, people show up as dots on that map).
4. **Grow it over time.** Load, explore a bit more, save again: the map gets bigger, not redone.
5. **Hand it off.** Download gives you the image + yaml for the report or for Foxglove.

Demo line: "We mapped this room earlier and saved it. We just powered the rover on, loaded the map,
and it already knows the room: watch it drive straight to the door without exploring first."

## How the rover finds itself on a loaded map (done 11/11)

SLAM can't recognise a room from nothing the way GPS works. It needs a rough starting guess, and then
its scan matching snaps to the exact spot as the LiDAR's view lines up with the saved map (usually
within a few scans; drive a metre if it looks off). The guess comes from, best first:

1. **"set rover position"** (maps panel, appears after a load): press on the map where the rover is
   and drag the way it faces; a ghost rover shows the pose; let go. Within ~1 m and ~20° is enough.
2. **Where the rover was parked when the map was saved.** Save now stores the rover's pose
   (`~/rover_trial/maps/<name>/pose.json`), so: map the room, park, save, power off… power on in
   the same spot, load: no clicks needed.
3. Where the map was started (maps saved before this change have no pose.json).

Under the hood: `rover_web_node` calls slam_toolbox `deserialize_map` with `START_AT_GIVEN_POSE`.

## To test

1. Drive or explore until the room is mapped. Park, save as `test1`.
2. Stop the stack, start it again: blank map.
3. Without moving the rover, load `test1`: the old map appears lined up around the rover.
4. Move the rover somewhere else, restart, load `test1`: it's in the wrong place. maps → set rover
   position, press where it really is, drag the way it faces: the map lines up (drive a little if needed).
5. Click a goal across the room: it should plan and drive through the remembered space.

## 11/12: the rover checks a loaded map itself

With `autoheal` on (default), 4 s after a load the supervisor compares the LiDAR with the map:

- **"map fits"**: the rover is where the map says. Nothing to do.
- **"map doesn't fit here: set rover position"**: it was loaded as if parked at the save spot, but
  the rover is somewhere else. maps → set rover position.
- Placed somewhere else and it fits → **in auto** it drives to the spot where the map was saved
  ("map fits · testing" → "map verified"). That drive is the proof that the saved map works for
  navigation. In manual it says "switch to auto to test it" and waits 3 minutes.

Details: [autoheal.md](autoheal.md#7-loaded-maps).
