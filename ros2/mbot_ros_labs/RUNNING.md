# What to run, per event

Each command block is one terminal. Package READMEs have the details.

The tables after each command list the launch arguments you're likely to change (`name:=value`). To see every argument a launch file takes, with its default:
```bash
ros2 launch <package> <file>.launch.py --show-args
```

**Build after pulling changes.** On the robot, build both workspaces: `mbot_ws` (camera and tag configs) and `mbot_ros_labs`. The sim runs in the container. Paths differ: on the robot the workspace is `~/mbot_ros_labs`; in the container it's `~/botlab_code/mbot_ros_labs`.
```bash
cd <mbot_ws> && colcon build --packages-select mbot_vision && source ~/.bashrc     # robot only
cd <mbot_ros_labs> && colcon build && source ~/.bashrc
```

**Robot base:** every hardware run needs this, plus RViz on the laptop if you want it.
```bash
ros2 launch mbot_bringup mbot_bringup.launch.py
```

**Camera and tags**
- Events 2 and 3 use the same tags: big tag N (1–9) is 90 mm, with a small 18 mm tag 10·N in its centre.
- The default tag config (`tags_custom48h12.yaml`) has these sizes, so no `tag_config` argument is needed. `tags_event3.yaml` is identical.
- If the printed sizes ever change, update the config. The detector scales every distance by configured size / real size.
- **Coverage range:** `view_range` = 1.0 m, the default in `level1.launch.py` and `survey.launch.py`. It is meant to hold at the angle limit `max_incidence_deg` = 60°. If you re-measure, keep the two as a pair: the distance at which tags are still reliably detected at that angle.
- A torn or scuffed tag is rejected outright (`max_hamming: 0`). If only one tag of a nested pair is detected, check the tag before the config.
- **Nested tags count as one:** the small inner tag 10·N is centred in the big tag N. The tag recorder and the patrol treat it as tag N (`merge_nested`, on by default). One wall tag gives one entry in the tag file and counts once toward `expected_tags`.

| `apriltag.launch.py` | Default | |
|---|---|---|
| `tag_config` | `tags_custom48h12.yaml` | Tag sizes file in `mbot_vision/config` (90 / 18 mm) |
| `composed` | `true` | Camera, rectify and AprilTag nodes in one process, so images are passed in memory. With three separate processes the detector lost most images once the robot was busy (about 1.7 detections/s with the camera at 10.8 Hz in `event3p1`). `false` = the old three processes |

---

## Event 1: path runs (accuracy and speed)

**Hardware:** start at the path's start pose.
```bash
ros2 run mbot_slam slam_node --ros-args -p publish_surface_only:=true                                             # SLAM (publishes map -> odom)
# controller: pick one (speed limits in mbot_nav/config/controller_{slow,fast}.yaml)
ros2 run mbot_nav controller_node --ros-args -p use_localization:=true \
  --params-file $(ros2 pkg prefix mbot_nav)/share/mbot_nav/config/controller_slow.yaml   # accuracy run
ros2 run mbot_nav controller_node --ros-args -p use_localization:=true \
  --params-file $(ros2 pkg prefix mbot_nav)/share/mbot_nav/config/controller_fast.yaml   # speed run
ros2 run mbot_nav controller_node --ros-args -p use_localization:=true \
  --params-file $(ros2 pkg prefix mbot_nav)/share/mbot_nav/config/controller_fast_pp.yaml   # speed run, pure pursuit
ros2 run mbot_nav event1_publisher                                         # sends the waypoints; the robot drives
# accuracy run: save the map at the end
ros2 run nav2_map_server map_saver_cli -f $HOME/maps/event1 --free 0.15
```

**Pure pursuit** (`controller_fast_pp.yaml`, which sets `controller: pure_pursuit`; or `-p controller:=pure_pursuit`) drives the path without stopping at the corners. It rounds each one, passing about 2.5 cm inside the waypoint; only the last waypoint is stopped at and turned to. Simulated: about 25 s for the path against about 42 s for RTR fast (the simulator matched the real RTR fast run, 43 s in `event1_fast_v8p1`). The corner speed is set by `pp.max_ang_vel`; the other knobs are in the yaml. It does not spin, so exploration and the patrols keep RTR (the default).

**Sim:** there is no Event 1 world or launch. `tools/controller_sim` runs either controller offline on the Event 1 path (`./build.sh && ./pp_sim pp` or `./pp_sim rtr`, with `key=value` overrides).

---

## Event 2: factory patrol

**Wall tags or crate tags?** If the Event 2 tags turn out to be on crates (Event 3 style), add `crate_mode:=true` to **both** Level 1 and the patrol.
- **What it treats as one target:** tags 2p−1 and 2p (and their nested 10× tags) are the four faces of one crate. Tag 2p−1 is on two opposite faces, 2p on the other two. Tags 1, 2, 10 and 20 all mean "crate 1/2".
- **Level 1:** the recorder writes one entry per crate (centre, orientation, best-seen face), and `expected_tags` counts crates. It also paints the crates recorded so far into `/map_nav`, which Level 1's planner uses.
- **Patrol, per crate:** it drives to the face with the most free space in front of it. It accepts any tag of that crate within 50 cm, then does the 360° turn.
- **Patrol, crates in the map:** the lidar can't see crates, so the patrol paints the crates from the tag file into the planning map (`/map_nav`).
- **Old tag files work:** files recorded without crate mode (separate 1 and 2 entries) load fine with `crate_mode:=true`. The patrol merges each pair into one crate.
- **Two limits:**
  - **Unseen crates:** a crate the camera hasn't seen yet is invisible to Level 1's planner. Watch the first approach to each crate. Bumping a crate makes SLAM lose its heading, and everything recorded afterwards is wrong.
  - **Level 3:** the patrol can't localize from a crate tag (it can't tell which of two faces it sees), so it relies on the particle filter.
- **Crate size:** 10 cm is assumed (`crate_size` on `tag_recorder` and `patrol`). If the Event 2 crates differ, set it.

### Level 1: explore and record the tags
**Sim:**
```bash
ros2 launch mbot_sim sim_exploration.launch.py map_out:=$PWD/l1_map tags_out:=$PWD/l1_tags.yaml
```
**Hardware:**
```bash
ros2 launch mbot_vision apriltag.launch.py
ros2 launch mbot_patrol level1.launch.py publish_surface_only:=true tags_out:=$HOME/maps/arena_tags.yaml map_out:=$HOME/maps/arena   # view_range 1.0 m by default
```
For Event 2, each tag sits in its own small corridor. By default (`dead_ends`), at each exploration goal the robot drives down every dead-end corridor within 2.5 m and faces its end wall. When exploration is done, it visits any it hasn't, then sweeps. If the corridors are wider than about 0.65 m, set `corridor_width` a little above their width.
At the end it drives home and saves the map plus the tag file. Without `map_out`, save the map yourself with `map_saver_cli -f ... --free 0.15`.

| `level1.launch.py` | Default | |
|---|---|---|
| `tags_out` | `recorded_tags.yaml` | Tag file to write (a relative path means the current directory) |
| `map_out` | `''` | Path prefix to save the map at when done; empty = don't save |
| `expected_tags` | `4` | Stop sweeping once this many tags are recorded (nested pairs count once). Too high only costs time: it also stops when no unchecked wall is left |
| `view_range` | `1.0` | m: a wall counts as checked once the camera was this close (at ≤ 60°) |
| `sweep` | `true` | After exploring, drive to view the walls the camera hasn't checked |
| `dead_ends` | `true` | Drive down every dead end (a corridor or alcove up to `corridor_width` wide, with parallel sides at least 0.3 m deep, closed at the far end) and face its end wall from 0.35 m for 1.5 s, once each. While exploring: those within 2.5 m of each frontier goal (at most 90 s of detours per goal). Needs `spin_at_waypoints:=false`; with spins on, exploration doesn't stop for `tag_sweep`. After exploring: all the rest, before the sweep. Stops once `expected_tags` are recorded |
| `corridors_only` | `false` | Sweep only unchecked walls in narrow spaces: side walls of a corridor (next wall straight out within `corridor_width`) and dead-end walls (walls on both sides within `corridor_width`). Open walls and room corners are skipped, and in tight spots the sweep may stop closer to the wall or at up to 55° to it. Grey dots on `/tag_sweep/markers` = unchecked but not swept |
| `corridor_width` | `0.7` | m: for `dead_ends` and `corridors_only`, gaps up to this wide count as corridors |
| `refine` | `true` | Revisit tags seen only from far away, up close, before going home |
| `look_around` | `false` | Also turn toward unchecked walls at every exploration goal (more turning). Skipped at frontier goals while `spin_at_waypoints` is on |
| `spin_at_waypoints` | `false` | While exploring, look all around at the start position and at every frontier goal (not at the corners on the way): 6 stops 60° apart (`rtr.spin_step`), pausing 1.5 s at each (`rtr.spin_pause`) and turning at 0.8 rad/s between them (`rtr.spin_vel`). About 19 s each. The pauses matter: `tag_recorder` ignores detections while turning faster than 0.6 rad/s. Off again for the sweep and the drive home |
| `crate_mode` | `false` | Tags are on crates: record one entry per crate (see above) |
| `publish_surface_only` | `false` | Publish `/map` with thin walls: wall cells that don't touch free space are removed, which clears out thick walls and stray hits. The planner, exploration and the saved map all get the thin version; SLAM keeps its full map. Costs about 2% of the walls in replay. Not yet tested for Level 2/3 localization on the saved map |

| `sim_exploration.launch.py` | Default | |
|---|---|---|
| `tags_out`, `map_out` | `recorded_tags.yaml`, `''` | As above |
| `world` | `worlds/arena.yaml` | Sim world |
| `start_x`, `start_y`, `start_theta` | `0` | Start pose in the world |
| `sweep`, `crate_mode`, `dead_ends`, `corridors_only`, `corridor_width`, `spin_at_waypoints` | | As above |
| `tags` | `''` | Tags in the sim world: `''` = `worlds/arena_tags.yaml`, `none` = no wall tags |
| `world_crates` | `none` | Crate file for the sim world, to test crate mode |
| `seed` | `-1` | Sim noise seed (-1 = random) |
| `rviz` | `true` | |

### Level 2: patrol from the Level 1 start
**Sim:**
```bash
ros2 launch mbot_sim sim_patrol.launch.py level:=2 map:=$PWD/l1_map.yaml tags:=$PWD/l1_tags.yaml
```
**Hardware:** place the robot at the Level 1 start.
```bash
ros2 launch mbot_vision apriltag.launch.py
ros2 launch mbot_patrol patrol.launch.py level:=2 map:=$HOME/maps/arena.yaml tags:=$HOME/maps/arena_tags.yaml
```
The patrol visits every tag in the tag file in ascending ID order. To test with fewer tags, such as a single nested tag, use a tag file that holds only those tags: record one, or delete entries by hand.

| `patrol.launch.py` | Default | |
|---|---|---|
| `level` | `2` | `2` = start at home with a known pose; `3` = unknown start, localize first |
| `map` | required | Level 1 map `.yaml` |
| `tags` | required | Level 1 tag file |
| `home_x`, `home_y`, `home_theta` | `0` | Start pose for Level 2, and where it returns at the end (map frame; m, rad) |
| `crate_mode` | `false` | Tags are on crates: one target per crate, approached from its face with the most room (see above) |

| `sim_patrol.launch.py` | Default | |
|---|---|---|
| `level`, `map`, `tags`, `crate_mode` | | As above |
| `start_x`, `start_y`, `start_theta` | `0` | Where the robot really is in the sim world. For Level 3, set it anywhere |
| `world_tags` | `''` | Tags in the sim world: `''` = `worlds/arena_tags.yaml` (the true wall tags), `none` = no wall tags |
| `world_crates` | `none` | Crate file for the sim world, to test crate mode |
| `world`, `seed`, `rviz` | | As for `sim_exploration` |

The sim world's contents come from `world_tags` and `world_crates`, never from `tags:=`. A recording error therefore shows up in the sim as it would on the robot.

**Crate mode in the sim:** use any crate file in the `worlds/arena_crates.yaml` format as the world, with no wall tags:
```bash
ros2 launch mbot_sim sim_exploration.launch.py crate_mode:=true tags:=none world_crates:=<crates.yaml> map_out:=$PWD/l1_map tags_out:=$PWD/l1_tags.yaml
ros2 launch mbot_sim sim_patrol.launch.py level:=2 crate_mode:=true world_tags:=none world_crates:=<crates.yaml> map:=$PWD/l1_map.yaml tags:=$PWD/l1_tags.yaml
```

### Level 3: patrol from an unknown start
The robot localizes itself, then patrols. It looks around in 60° steps with a 1.5 s pause at each (`localize_spin_step_deg`, `localize_spin_pause`), drives a little into open space, and repeats. It stops as soon as it is localized, either by the particle filter or by a known tag seen up close.

**Sim:** give it any start pose.
```bash
ros2 launch mbot_sim sim_patrol.launch.py level:=3 map:=$PWD/l1_map.yaml tags:=$PWD/l1_tags.yaml start_x:=1.6 start_y:=1.2 start_theta:=2.0
```
**Hardware:**
```bash
ros2 launch mbot_vision apriltag.launch.py
ros2 launch mbot_patrol patrol.launch.py level:=3 map:=$HOME/maps/arena.yaml tags:=$HOME/maps/arena_tags.yaml
```

---

## Event 3: warehouse (stack green crates on red)

### Mapping run (before the timed run, not scored)
**Sim:**
```bash
ros2 launch mbot_sim sim_survey.launch.py crates_out:=/tmp/crates.yaml map_out:=/tmp/arena3
```
This is autonomous mode, which is unreliable: the robot can bump into crates the camera hasn't seen yet.

**Hardware:** start at START facing +x (along the bottom wall), fork down. Drive by teleop.
```bash
ros2 launch mbot_vision apriltag.launch.py
ros2 launch mbot_warehouse survey.launch.py publish_surface_only:=true crates_out:=$HOME/maps/crates.yaml
ros2 run teleop_twist_keyboard teleop_twist_keyboard
# the camera should see every crate from within ~0.8 m; don't bump crates (the lidar can't see them). Then:
ros2 run nav2_map_server map_saver_cli -f $HOME/maps/arena3 --free 0.15
```
Autonomous alternative (not recommended, keep teleop ready to take over): `survey.launch.py mode:=auto publish_surface_only:=true crates_out:=$HOME/maps/crates.yaml map_out:=$HOME/maps/arena3`. It explores, sweeps the camera over every wall within `view_range`, and saves the map itself.

| `survey.launch.py` | Default | |
|---|---|---|
| `mode` | `manual` | `manual` = SLAM + crate recorder, you drive; `auto` = also explores and sweeps the camera |
| `crates_out` | `crates.yaml` | Crate file to write |
| `green_if` | `x < 0.915` | Python expression in the crate centre `x`, `y` (map frame) that is true for green crates |
| `map_out` | `''` | Auto mode: path prefix to save the map at when done |
| `view_range` | `1.0` | Auto mode: m, camera coverage range |
| `publish_surface_only` | `false` | Publish `/map` with thin walls: wall cells that don't touch free space are removed, which clears out thick walls and stray hits. The planner, exploration and the saved map all get the thin version; SLAM keeps its full map. Costs about 2% of the walls in replay. Not yet tested for Level 2/3 localization on the saved map |

`sim_survey.launch.py` takes `crates_out` and `map_out`, plus the sim arguments `world`, `world_crates`, `crate_jitter_pos`, `crate_jitter_yaw_deg`, `seed` and `rviz` (see the timed run).

**Check `crates.yaml`:** it needs 8 crates, one green and one red per pair. Colors come from `green_if` (default `x < 0.915`). Fix `color`, `pair`, `x` or `y` by hand if they're wrong.

### Timed run
**Sim:** the map and crates can come from the mapping run, or from ground truth:
```bash
S=$(ros2 pkg prefix mbot_sim)/share/mbot_sim/worlds
ros2 launch mbot_sim sim_warehouse.launch.py map:=$S/arena.yaml crates:=$S/arena_crates.yaml
# robustness check: real crates moved, mission uses the original file
ros2 launch mbot_sim sim_warehouse.launch.py map:=$S/arena.yaml crates:=$S/arena_crates.yaml crate_jitter_pos:=0.03 crate_jitter_yaw_deg:=10 seed:=11
```
The score appears as `WAREHOUSE SCORE` lines in the log, or with `ros2 topic echo /sim/judge`.

| `sim_warehouse.launch.py` | Default | |
|---|---|---|
| `map` | required | Map the mission uses |
| `crates` | required | Crate file the mission uses |
| `world` | `worlds/arena.yaml` | Real walls in the sim |
| `world_crates` | `worlds/arena_crates.yaml` | Where the crates really are in the sim |
| `crate_jitter_pos` | `0.0` | m: move each real crate randomly by up to this |
| `crate_jitter_yaw_deg` | `0.0` | deg: rotate each real crate randomly by up to this |
| `home_x`, `home_y`, `home_theta` | `0` | Start pose (same for the sim robot and the mission) |
| `seed` | `-1` | Random seed for jitter and noise (-1 = random) |
| `rviz` | `true` | |

**Hardware:** start at START facing +x, **fork fully down** (the fork's zero is read at startup).
```bash
ros2 launch mbot_vision apriltag.launch.py
ros2 launch mbot_warehouse warehouse.launch.py map:=$HOME/maps/arena3.yaml crates:=$HOME/maps/crates.yaml
```
This also starts `fork_node`. Pass `fork:=false` if it is already running.

| `warehouse.launch.py` | Default | |
|---|---|---|
| `map` | required | Map from the mapping run |
| `crates` | required | Crate file from the mapping run |
| `home_x`, `home_y`, `home_theta` | `0` | Start pose (map frame); `0` = where the mapping run started |
| `fork` | `true` | Start `fork_node`; `false` if it's already running, or in the sim |

**Fork check (once, before the first run):** start with the fork fully down.
```bash
ros2 run mbot_warehouse fork_node                 # add --ros-args -p direction:=-1 if it moves the wrong way
ros2 topic pub --once /fork/target_height std_msgs/msg/Float32 "{data: 0.02}"
ros2 topic echo /fork/height
```
Then try `0.132`, the stack height. If the rack can't reach it, set `max_height`. Once `direction` and `max_height` are known, put them in the `fork_node` defaults.

**Pick test (no map):** line up with / pick up one crate in front of the robot. Place the robot 20–35 cm in front of a forkable face (the one with tag `2*pair-1`), roughly facing it, fork fully down.
```bash
ros2 launch mbot_vision apriltag.launch.py
ros2 launch mbot_warehouse pick_test.launch.py pair:=1                  # align, insert, lift, back out, put down
ros2 launch mbot_warehouse pick_test.launch.py pair:=1 insert:=false    # line-up only
```
Each align step logs the lateral / heading / fork error; the last line is `PICK TEST DONE: ...`. Options: `hold` (s up, `3.0`), `put_down` (`true`), `fork` (`true`). Ctrl-C and relaunch for another try.

**Pick-and-place test (no map):** pick up crate `pair` and stack it on crate `place`. The two crates must carry different pair numbers. Set them up like this:
- **Crate `pair`:** place the robot 20–35 cm in front of the face with tag `2*pair-1`, as for the pick test.
- **Crate `place`:** nearby, for example side by side with the first crate. The camera must see one of its faces (either tag) from the start position.
- **Fork:** fully down at launch.
```bash
ros2 launch mbot_warehouse pick_test.launch.py pair:=1 place:=2         # pick crate 1, stack it on crate 2
```
1. At the start, the robot records where crate `place`'s face is, using odometry. If it sees two faces of that crate, it uses the one it sees most.
2. It picks up crate `pair`: align, insert, lift, back out 15 cm.
3. It drives by odometry to a spot in front of the recorded face. If the straight line would pass close to crate `place`, it goes via a point farther out.
4. It raises the fork to stack height, aligns on crate `place`'s tag, inserts, lowers to release height, backs out and drops the fork.

The last line is `PICK TEST DONE: PICKED UP ..., STACKED on crate 2`. It reads `FAILED to stack` if it couldn't stack, and then the crate is put down where it is. If crate `place` isn't visible at the start, the test stops before picking anything up.

| `pick_test.launch.py` | Default | |
|---|---|---|
| `pair` | `1` | Crate to pick up (the robot faces its tag `2*pair-1`) |
| `place` | `0` | Crate to stack it on; `0` = no stacking, put it back down after `hold` |
| `insert` | `true` | `false` = line up only, no insert |
| `hold` | `3.0` | s holding the crate up (pick test only) |
| `put_down` | `true` | Put the crate back down after the hold (pick test only) |
| `fork` | `true` | Start `fork_node`; `false` if it's already running |
| `align_fork_error` | `0.0035` | m: aligned when the worst tine is this close to the tag's centre line |
| `align_heading_deg` | `2.0` | deg: ... and the heading is within this |
| `align_along_tol` | `0.04` | m: ... and the distance to the tag is this close to the target |
| `align_tries` | `6` | Align steps before giving up |
| `max_fork_error` | `0.012` | m: abort an insert (back out, re-align) above this tine error |
| `stop_x` | `0.077` | m: the insert ends when the tag is this far ahead of the axle |

**First hardware runs:** start with one crate pair in open space, and build up from a single pick to a single stack to the full run. Things to tune as you go:
- `stop_x`: if the crate gets pushed, increase it; if the tines go in too shallow, decrease it.
- `approach_clearance` (warehouse node, `0.20` m): when picking or stacking, the robot prefers crate faces whose approach line stays at least this far from walls and other crates. If a crate has no such face, it uses the face with the most room. Raise it if the robot still clips walls on the approach; lower it if it keeps choosing faces that are far away. `tight_face_penalty` (`1.0` m) is how much farther it will drive to pick up from a roomy face instead of a tight one.
- `FORK_ENTRY`: raise it if the tines catch the slot's bottom slat.
- `FORK_STACK`: raise it if the carried crate scrapes the red one.
- `scan_mask` sectors: compare `/scan` and `/scan_masked` in RViz with the fork up.
