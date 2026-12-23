# Setup and simulation

The Linux target is Ubuntu 24.04 with ROS 2 Jazzy. Run the commands from the root of this repository.

## Start the simulator

The simulator uses the course packages and the bundled message definitions. Install ROS 2 Jazzy, its build tools, and `rosdep` before running this sequence.

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths ros2/mbot_ros_labs ros2/mbot_ros2_ws/mbot_interfaces \
  --ignore-src --rosdistro jazzy -r -y
colcon build --base-paths ros2/mbot_ros_labs ros2/mbot_ros2_ws/mbot_interfaces \
  --symlink-install --packages-up-to mbot_slam mbot_sim
source install/setup.bash
ros2 launch mbot_sim sim_exploration.launch.py rviz:=false sweep:=false
```

The launch file starts the 2D simulator, SLAM, frontier exploration, the planner, and the motion controller. Use `rviz:=true` on a machine with a graphical session. The launch defaults to the bundled arena world. See the [simulator reference](../ros2/mbot_ros_labs/mbot_sim/README.md) for world, sensor, and AprilTag options.

## Set up the physical robot

Initialize the pinned camera, LiDAR, and Dynamixel dependencies from the repository root.

```bash
git submodule update --init --recursive
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths ros2 --ignore-src --rosdistro jazzy \
  --skip-keys=libcamera -r -y
colcon build --base-paths ros2 --symlink-install
source install/setup.bash
```

The camera package needs the system's libcamera installation. The stock bringup launch is `ros2 launch mbot_bringup mbot_bringup.launch.py`. Hardware wiring, camera calibration, and the micro-ROS agent depend on the robot configuration. See the [bringup workspace guide](../ros2/mbot_ros2_ws/README.md) for those details.

Build the Pico firmware with the Pico SDK and the ARM toolchain available.

```bash
cmake -S firmware -B firmware/build
cmake --build firmware/build
```

Set `PICO_SDK_PATH` before running CMake. The snapshot includes the linked micro-ROS library. Follow the [firmware guide](../firmware/README.md) for calibration and flashing, and the [servo guide](../servo/README.md) for optional Dynamixel configuration.

## Replay experiments

The course recordings and exported time series live in the original project workspace. This snapshot includes selected results and retains the original plotting scripts under [ROS experiments](../ros2/mbot_ros_labs/mbot_rosbags/) and [firmware experiments](../firmware/rosbags/). Use the corresponding recordings and CSV exports when reproducing those plots.
