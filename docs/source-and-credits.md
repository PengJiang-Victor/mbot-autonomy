# Source and credits

This is a portfolio snapshot of a team project from the University of Michigan ROB 550 BotLab. The project report credits Ankur Prasad, Jay Choi, James Wade, and Peng Jiang. The MBot Project supplied the course platform and starter packages.

| Snapshot | Original branch | Commit |
| --- | --- | --- |
| `ros2/mbot_ros_labs` | `james/competition` | `21f029e44eee9d1a68c2d09bac2a0d0cb6bb634d` |
| `ros2/mbot_ros2_ws` | `james/competition` | `028f95a2dac8163ebd6222c5edda86402f3367cc` |
| `firmware` | `james/tuned_pid` | `86cc991ab2bf4646367c937934941e260e1067ea` |
| `servo` | `main` | `0d4d4fc915d116aad0c857c8634d397ab82e8559` |

The snapshots preserve the component source, launch files, runtime maps, and existing notices. Camera, LiDAR, and Dynamixel dependencies are pinned Git submodules. The firmware includes its required micro-ROS library and the robot-description package includes its model meshes.

The [results](results.md) summarize checkpoint experiments from the team report. The included plots and map comparison are portfolio copies of project figures. The recorded ROS bags and bulk experimental exports are in the original project folders.

Licenses are component-specific. See the original [firmware license](../firmware/LICENSE), [robot-control library notice](../firmware/rc/LICENSE), ROS package manifests, and upstream submodule licenses.
