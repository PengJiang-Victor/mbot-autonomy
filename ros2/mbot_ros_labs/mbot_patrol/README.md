# mbot_patrol

Event 2 task logic.

## tag_recorder (Level 1)
Runs during mapping. Turns every AprilTag detection into a map-frame pose (through
TF) and keeps a robust estimate per tag. It writes them to a YAML file about once
a second, and once more on shutdown, so the file is valid whenever you stop it:

```yaml
frame: map
family: tagCustom48h12
tags:
- {id: 1, x: 2.1285, y: 0.801, z: 0.0604, yaw_deg: -179.44, n: 131, spread_m: 0.0116}
```
`yaw_deg` is the direction the tag faces. `n` is the number of accepted detections.
`spread_m` is the median distance of the detections from the estimate; a few cm or
less is good.

```bash
# On the robot, alongside your mapping/exploration launch:
ros2 run mbot_patrol tag_recorder --ros-args -p output_file:=$HOME/maps/arena_tags.yaml
# In the simulator it runs automatically:
ros2 launch mbot_sim sim_exploration.launch.py tags_out:=$HOME/botlab_code/mbot_ros_labs/arena_tags.yaml
```
Save the tag file next to the map you save with `map_saver_cli`; the patrol node needs both.

**Nested tags:** the small tag 10·N sits in the centre of tag N, so it gives the same position and facing. With `merge_nested` (default true), the recorder files its detections under tag N. A nested pair is then one tag in the file and in `tag_sweep`'s `expected_tags` count. The patrol does the same: it visits tag N once and recognizes it from either tag. Older files that list both N and 10·N load as just N.

**Detections it ignores:**
- farther than `max_range` (1.0 m),
- taken while turning faster than `max_turn_rate` (0.6 rad/s),
- of tags seen more than `max_incidence_deg` (60°) off their normal.

A tag is written once it has `min_observations` (5) accepted detections. The 10 s
summary in the log shows each tag's `n` and spread, plus the rejected count for each reason.

**Inputs:**
- `/detections`,
- TF `map → <family>:<id>` and `camera → <family>:<id>`,
- `/gyrodom`.

**Outputs:**
- the YAML file,
- `/recorded_tags` (MarkerArray in the map frame, shown in `sim.rviz`).

**Near and far detections:** detections up to `max_range` (2.5 m) are accepted, so a
tag is recorded as soon as it's seen. Once a tag has 3 or more detections within
`precise_range` (1.0 m), only those close-up ones are used, and the file marks it
`precise: true`. `closest_m` is the closest distance it was seen from. Level 2 only
needs to know a tag exists and roughly where; the patrol sees it up close anyway.

## tag_sweep + level1.launch.py
Exploration finishes when the lidar has seen everything, but the camera sees far less.
`tag_sweep` tracks which wall faces the camera has checked: within `view_range` (1.0 m),
inside the field of view, in line of sight, and not while turning fast. After
`/exploration_done` it drives to viewpoints facing unchecked walls, until
`expected_tags` (4) tags are recorded or nothing reachable is left. Then it drives home,
turns to the start heading and publishes `/level1_done`.

```bash
ros2 launch mbot_patrol level1.launch.py tags_out:=$HOME/maps/arena_tags.yaml view_range:=1.0
```
**Before the competition:** measure how far away the real camera still detects a tag,
and set `view_range` (and the simulator's `tag_max_range`) to match. `look_around:=true`
also turns toward unchecked walls at every frontier goal. It finds tags sooner but turns
a lot more.

**Refine step:** before returning home, the sweep visits each tag still recorded from
far detections only. It stops 0.6 m in front of the tag and faces it for 1.5 s (at
most 20 s per tag), so the file ends up with close-up poses. Turn it off with
`refine:=false`. Pass `map_out:=<path prefix>` to save the map automatically when
Level 1 is done (map_saver_cli with `--free 0.15`).

## patrol (Levels 2 and 3)
Visits every tag in the tag file in ascending ID order. For each tag it:
1. drives to a reachable spot 0.22 m in front of it (`standoff`, same as `crate_standoff`;
   0.27 / 0.34 m or up to 0.6 rad off-axis if blocked),
2. faces it and confirms a detection within 50 cm (camera ~0.3 m away). If the live
   detection shows the stored pose was off, it re-aims from the live pose,
3. turns 360° in four 90° steps.

Then it returns home and turns to the home heading. The status is on `/patrol/status`,
and the markers on `/patrol/markers` show the visit order and current goal.

```bash
# Level 2: robot at the Level 1 start; the patrol sets the initial pose there
ros2 launch mbot_patrol patrol.launch.py level:=2 map:=$HOME/maps/arena.yaml tags:=$HOME/maps/arena_tags.yaml
# Level 3: robot anywhere; global localization (looking around in 60 deg steps with 1.5 s pauses,
#          then driving a little, until /localized or a known tag is seen), then patrol
ros2 launch mbot_patrol patrol.launch.py level:=3 map:=... tags:=...
```
`patrol.launch.py` starts map_server, localization_node, navigation_node,
controller_node and the patrol node. Home defaults to the map origin, which is the
Level 1 start for a slam_node map.

## Crate mode (`crate_mode:=true`, for both Level 1 and the patrol)

Use this if the tags are on crates, Event 3 style. Tag 2p−1 is on two opposite faces
and 2p on the other two, plus the nested 10× tags. Tags 2p−1 and 2p are then one
target, keyed by the odd ID.

**Level 1:** `tag_recorder` turns each detection into a crate centre (half a crate
behind the tag) and writes one entry per crate:
- `cx`, `cy`: the crate centre.
- `crate_yaw_deg`: the crate's orientation, from the faces' yaws modulo 90°.
- `odd_yaw_deg`: the facing direction of one face with the odd tag (the opposite face
  has it too). A majority vote over all sightings. Level 3 uses it to cut the
  candidates from four faces to two; older files without it still work.
- `x`, `y`, `yaw_deg`: the best-seen face. These keep `tag_sweep`'s refine step working.

`expected_tags` then counts crates.

In crate mode the recorder also publishes `/map_nav`: the SLAM map with the crates
recorded so far painted in. Level 1's `navigation_node` plans on it (the
`exploration.launch.py` argument `nav_map`). A crate the camera hasn't seen yet is
still invisible to the planner.

**Patrol, for each crate:**
1. It scores the four faces by the free space in front of them, up to 1 m. Walls,
   unknown space and other crates count as blocked.
2. It drives in front of the best face, `crate_standoff` (launch argument, default 0.22 m) from the face
   to the robot centre, and tries spots farther out (+5, +12 cm) or the next face if no
   spot there is reachable.
3. It accepts any tag of that crate within 50 cm, then does the 360° turn.

**Patrol, other behaviour in crate mode:**
- The lidar doesn't see crates, so the patrol paints them into `/map_nav`, and
  `navigation_node` plans on that.
- The tag check only verifies the localization (it never re-seeds).
- **Level 3 crate seeding.** The crate looks the same after a 180° turn, so a sighting
  of tag 5 puts the robot in front of one of two faces (all four if the file has no
  `odd_yaw_deg`). The patrol drops a candidate if the robot couldn't be there: not free
  in the map (crates painted in, `seed_clearance` 0.08 m), or a wall or crate between it
  and the face. Each candidate needs `tag_check_count` agreeing sightings within
  `crate_seed_window` (3 s); they are compared as map→odom offsets, so a turning robot
  still lines up.
  - One place left: `/initialpose` there right away.
  - Several left: wait until the particle cloud is tight (< 0.10 m) and the filter's
    pose matches exactly one (`tag_check_dist`, 20°), then seed there.
  - None left: warn (map or tag file off) and keep turning / driving.

  Sightings count from the start, but seeding waits for the filter's first
  `/particle_cloud`. Crates near walls usually settle it at once for one of their two
  tags (the mirror face is against the wall); the other tag needs the filter.
- Tag files recorded without crate mode also work: each pair's entries are merged into
  one crate.

In the simulator:
```bash
ros2 launch mbot_sim sim_exploration.launch.py map_out:=$PWD/l1_map tags_out:=$PWD/l1_tags.yaml
ros2 launch mbot_sim sim_patrol.launch.py level:=2 map:=$PWD/l1_map.yaml tags:=$PWD/l1_tags.yaml
ros2 launch mbot_sim sim_patrol.launch.py level:=3 map:=$PWD/l1_map.yaml tags:=$PWD/l1_tags.yaml start_x:=1.6 start_y:=1.2 start_theta:=2.0
```
The simulator's judge logs each survey, whether it's in order, and the return score.
