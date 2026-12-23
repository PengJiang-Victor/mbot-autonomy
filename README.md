

https://github.com/user-attachments/assets/abd99155-d795-4d6a-be22-70124ddd111c

# MBot Autonomous Navigation

ROS 2 autonomy stack for a differential-drive MBot, developed by Team 8 in the University of Michigan ROB 550 BotLab. The project spans wheel control on a Raspberry Pi Pico and SLAM, localization, planning, and exploration on a Raspberry Pi 5.

![Occupancy maps from the same ROS bag, with gyrodometry-based mapping on the left and particle-filter SLAM on the right](results/mapping-comparison.png)

## Task Demonstration

This 2:15 clip shows the MBot performing the task.

<video controls preload="metadata" width="720" src="results/mbot-task-demonstration.mp4"></video>

[Open the demonstration video (MP4)](results/mbot-task-demonstration.mp4)

## What the robot does

- **Controls motion.** Calibrated feedforward and PID track wheel speed. Encoder and IMU measurements provide gyrodometry for waypoint following.
- **Builds and uses a map.** Deskewed 2D LiDAR scans update a log-odds occupancy grid. A particle filter estimates the robot's pose for localization and SLAM.
- **Plans and explores.** A* uses an obstacle-distance cost grid. Frontier exploration searches reachable free space and groups the boundary cells that touch unknown space.
- **Surveys with AprilTags.** Competition packages record tag and crate poses and coordinate patrol and forklift tasks. A lightweight 2D simulator exercises the navigation stack without the physical robot.

## Selected results

| Test | Observation |
| --- | --- |
| 0.5 m/s velocity step | Feedforward plus PID tracked the target more closely than feedforward alone. |
| Two full clockwise rotations | Final heading error was 17.6° with wheel odometry and 5.3° with IMU-assisted gyrodometry. |
| Mapping on the same ROS bag | The SLAM map showed thinner, more consistent wall boundaries. |
| Particle-filter timing | Both runs stayed below 100 ms on average at 500 particles. The slower run's fit gave about 600 particles at 10 Hz on average. |

See the [results and figures](docs/results.md) for the timing table, velocity plots, and measurement context.

## Code and setup

| Component | Source |
| --- | --- |
| Pico firmware and low-level control | [firmware](firmware/) |
| Navigation, mapping, and particle-filter localization | [mbot_nav](ros2/mbot_ros_labs/mbot_nav/) · [mbot_slam](ros2/mbot_ros_labs/mbot_slam/) |
| Simulator, AprilTag patrol, and warehouse missions | [mbot_sim](ros2/mbot_ros_labs/mbot_sim/) · [mbot_patrol](ros2/mbot_ros_labs/mbot_patrol/) · [mbot_warehouse](ros2/mbot_ros_labs/mbot_warehouse/) |
| Robot interfaces, bringup, and vision | [mbot_ros2_ws](ros2/mbot_ros2_ws/) |
| Dynamixel integration | [servo](servo/) |

Start with the [ROS 2 build and simulation guide](docs/setup.md). The [source and credits](docs/source-and-credits.md) page records the original revisions, package ownership, and data provenance.
