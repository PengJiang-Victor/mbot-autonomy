# mbot_sim

Lightweight 2D simulator for the MBot Classic. It replaces the robot (firmware,
lidar driver and robot_state_publisher) so the rest of the stack runs unchanged
and offline: SLAM, localization, planning, the controller and exploration.

The world is any map_server-style `.yaml` + image, such as a map you saved with
`map_saver_cli`. Occupied cells are walls. Everything outside the image is empty.

## What it publishes

| Topic / TF | Same as the real robot? | Notes |
|---|---|---|
| `/cmd_vel` (sub) | yes | Twist; zero after 0.5 s without a command |
| `/odom`, `/gyrodom` | yes | wheel / wheel+gyro odometry with drift |
| TF `odom → base_footprint` | yes | from gyrodom, like the firmware |
| `/scan` | yes | frame `lidar_link` (mounted backwards), 1080 rays, 10 Hz, noise + dropouts |
| static TF `base_footprint → base_link → lidar_link / camera` | yes | from the URDF |
| `/sim/world_map` | sim only | the true world (frame `sim_world`) |
| `/sim/ground_truth`, `/sim/ground_truth_path` | sim only | true pose |
| `/sim/pose_error` | sim only | estimate − truth in the map frame: x, y (m), z = yaw (deg). Also logged every 5 s |
| `/detections` + TF `camera → tagCustom48h12:<id>` | yes | simulated apriltag_ros, 10 Hz (see AprilTags below) |
| `/sim/tags` | sim only | true tag positions (RViz markers) |
| `/sim/judge` | sim only | Event 2 patrol score so far (std_msgs/String) |

The simulator never publishes `/map` or `map → odom`; your SLAM or localization node does that.

## Worlds
The default world is `worlds/arena.yaml`, the competition-style 4 × 4 arena
(0.61 m posts) with START at (0, 0) facing +x. To make another one, write a
layout file of walls between grid posts (see `worlds/arena_layout.yaml`) and run:
```bash
ros2 run mbot_sim make_world my_layout.yaml ~/botlab_code/mbot_ros_labs/src/mbot_sim/worlds/my_world
```
Any saved map `.yaml` also works as a world.

## AprilTags
Tags are read from `<world>_tags.yaml` next to the world, e.g. `worlds/arena_tags.yaml`
(override with `tags:=<file>`, or turn them off with `tags:=none`). Each tag has an id,
a position, the direction it faces, and optionally a `box` crate that is added as an obstacle.

The simulator publishes exactly what `mbot_vision/apriltag.launch.py` publishes on
the robot: `/detections` (AprilTagDetectionArray, every frame, even when empty) and
TF `camera → tagCustom48h12:<id>`. The tag frame has z pointing out of the tag
toward the camera, x to the right and y up. A tag is detected when it is
- in the camera field of view (62.2° × 48.8°) and fully in the 640×480 image,
- between `tag_min_range` and `tag_max_range` (0.04–1.2 m) from the camera,
- facing the camera within `tag_max_incidence_deg` (60°),
- not hidden behind a wall.

Detections have noise (`tag_pos_noise`, `tag_rot_noise_deg`) and drop out
(`tag_detect_prob`). The field-of-view and range values are estimates, since the
real camera calibration isn't in the repo, so check them against the robot.

## Event 2 judge
With tags loaded, the sim scores the patrol from ground truth and logs `[judge]` events:
- A tag is **within 50 cm** when it is in view and the camera is ≤ 0.5 m from it.
- A tag is **surveyed** when the robot then turns ≥ 350° while staying within 10 cm of one spot.
- **Order:** +25 for each survey in ascending-ID order.
- **Return:** when the robot stops (2 s) within 0.5 m of home after a survey, the final pose
  error is scored with the Level 1 tiers (200/150/100/50).

Home is the start pose by default. For Level 3, set it to the real START with
`home_x:=0.0 home_y:=0.0 home_theta:=0.0`.

## Event 3: forklift and crates
With `crates:=worlds/arena_crates.yaml` (see `mbot_sim/crates.py`), the sim adds:
- **Crates:** they can be picked up, carried and stacked.
  - The tines must enter the slots: about ±8 mm of side clearance, at slot height.
  - A lift needs at least 6 cm of fork under the crate.
  - A crate stacks if it is put down within 4 cm of the centre of the crate below. Otherwise it topples.
- **Fork:** replaces `fork_node`. It takes `/fork/target_height` and publishes `/fork/height`.
- **Lidar:** it only sees a stacked crate, not a crate on the floor (the scan plane is at 184 mm). When the fork is up, the rack bars block ±29–44°, and a lifted crate blocks the beams it covers.
- **Camera:** crates block the line of sight. A carried crate hides the camera until it is lifted high.
- **Judge:** on `/sim/judge`, and as `WAREHOUSE SCORE` lines in the log. +100 per stacked pair, +50 per pair that touches.
- **Markers:** `/sim/crates`.
- **Layout options:** `crate_jitter_pos`, `crate_jitter_yaw_deg` and `shuffle_pairs` vary the layout.

```bash
# mission on ground truth (map = world, crates = world crates):
ros2 launch mbot_sim sim_warehouse.launch.py \
    map:=$(ros2 pkg prefix mbot_sim)/share/mbot_sim/worlds/arena.yaml \
    crates:=$(ros2 pkg prefix mbot_sim)/share/mbot_sim/worlds/arena_crates.yaml \
    crate_jitter_pos:=0.03 crate_jitter_yaw_deg:=10
# autonomous mapping run (SLAM + crate_recorder):
ros2 launch mbot_sim sim_survey.launch.py crates_out:=/tmp/crates.yaml map_out:=/tmp/arena3
```

## Frontiers
`exploration_node` publishes `/frontiers` (MarkerArray, map frame): yellow = frontier
cells, cyan = cluster points (goal candidates), red = current goal. `sim.rviz` shows it.

## Run

Build in the container (`colcon build` in `mbot_ros_labs`), then `source ~/.bashrc`.

```bash
# Exploration: sim + slam_node + navigation + controller + exploration + RViz
ros2 launch mbot_sim sim_exploration.launch.py          # arena world by default

# Simulator + RViz only; run whatever you want on top
ros2 launch mbot_sim sim.launch.py world:=/path/to/map.yaml start_x:=0.0 start_y:=0.0 start_theta:=0.0

# Drive by hand
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

### Frames: `slam_mode`
- `slam_mode:=true` (default; SLAM and exploration): `slam_node` puts the map
  frame at the robot's start pose, and the sim aligns the true world to that.
- `slam_mode:=false` (localization on a saved map): use this when the localization
  node loads the same map as the world. The map frame is then the world map's frame.
  Example for Level 3 (random start, global localization):
  ```bash
  ros2 launch mbot_sim sim.launch.py world:=<map.yaml> slam_mode:=false start_x:=1.2 start_y:=-0.4 start_theta:=2.0
  # + map_server with the same yaml, and
  ros2 run mbot_slam localization_node --ros-args -p global_localization:=true
  ```

### Picking a start pose
Saved SLAM maps have (0, 0, 0) where the robot started when the map was made,
so the default start pose is a good one. The sim warns at startup if the start
pose is inside a wall.

## Tuning realism (ROS parameters on `mbot_sim`)
- **Motors:** `motor_tau_lin`, `motor_tau_ang` (response lag), `max_lin_accel`,
  `max_ang_accel`, `max_lin_vel`, `max_ang_vel`.
- **Odometry:** `odom_lin_scale_err`, `odom_ang_scale_err` (fixed calibration
  error), `odom_lin_noise`, `odom_ang_noise`, `gyro_bias`, `gyro_noise`.
  Odometry errors only apply while the wheels are turning.
- **Lidar:** `scan_rate`, `scan_num_rays`, `scan_range_noise`, `scan_dropout_prob`.
- **Other:** `robot_radius` (collisions), `unknown_is_obstacle`, `seed` (-1 = random).

Pass them with `--ros-args -p name:=value` when you run `sim_node` directly, or
add them to `launch/sim.launch.py`.

## Limits: what not to trust the sim for
- **Controller tuning** (speed run, final-pose accuracy): motor dynamics, wheel
  slip and firmware timing here are rough approximations. Tune on the robot.
- **Map quality:** a ray-cast lidar on a perfect map is cleaner than a real lidar.
- **Collisions:** the robot is a circle (`robot_radius`). Driving into a wall
  stops the body, but the wheels keep slipping, so odometry keeps counting, as on
  the real robot.
- **Not simulated:** camera images (only detections are simulated). The forklift is
  geometric: crates do not slide or get pushed. A jam or a body contact blocks the robot.
- **Tag visibility:** it is geometric. Walls and crates block line of sight; glare and motion blur are not modelled.
