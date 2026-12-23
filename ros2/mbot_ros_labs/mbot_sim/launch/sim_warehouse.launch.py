"""Simulator + Event 3 warehouse mission (mbot_warehouse warehouse.launch.py).

  ros2 launch mbot_sim sim_warehouse.launch.py map:=<saved map .yaml> crates:=<crate file>
  # or straight from ground truth, without a mapping run:
  ros2 launch mbot_sim sim_warehouse.launch.py \\
      map:=$(ros2 pkg prefix mbot_sim)/share/mbot_sim/worlds/arena.yaml \\
      crates:=$(ros2 pkg prefix mbot_sim)/share/mbot_sim/worlds/arena_crates.yaml

The robot starts at START (0, 0, 0) = the map origin (map frame = world frame).
The crates in the world come from world_crates (default worlds/arena_crates.yaml),
optionally jittered / shuffled; the mission only knows what is in crates:=.
The judge (/sim/judge, and WAREHOUSE SCORE lines in the sim log) scores the stacks.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    share = get_package_share_directory('mbot_sim')
    sim_launch = os.path.join(share, 'launch', 'sim.launch.py')
    wh_launch = os.path.join(get_package_share_directory('mbot_warehouse'), 'launch',
                             'warehouse.launch.py')
    args = [
        DeclareLaunchArgument('map', description='saved map .yaml'),
        DeclareLaunchArgument('crates', description='crate file for the mission'),
        DeclareLaunchArgument('world', default_value=os.path.join(share, 'worlds', 'arena.yaml')),
        DeclareLaunchArgument('world_crates',
                              default_value=os.path.join(share, 'worlds', 'arena_crates.yaml')),
        DeclareLaunchArgument('crate_jitter_pos', default_value='0.0'),
        DeclareLaunchArgument('crate_jitter_yaw_deg', default_value='0.0'),
        DeclareLaunchArgument('seed', default_value='-1'),
        DeclareLaunchArgument('rviz', default_value='true'),
        # START pose, passed explicitly to both includes: launch arguments are not scoped
        # per include, and sim.launch.py's own default (nan) would otherwise reach warehouse
        DeclareLaunchArgument('home_x', default_value='0.0'),
        DeclareLaunchArgument('home_y', default_value='0.0'),
        DeclareLaunchArgument('home_theta', default_value='0.0'),
    ]
    home = {k: LaunchConfiguration(k) for k in ('home_x', 'home_y', 'home_theta')}
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(sim_launch),
        launch_arguments={
            'world': LaunchConfiguration('world'),
            'tags': 'none',
            'crates': LaunchConfiguration('world_crates'),
            'crate_jitter_pos': LaunchConfiguration('crate_jitter_pos'),
            'crate_jitter_yaw_deg': LaunchConfiguration('crate_jitter_yaw_deg'),
            'tag_min_range': '0.04',
            'tag_pos_noise': '0.008',
            'tag_rot_noise_deg': '1.5',
            'tag_noise_scales_with_distance': 'true',
            'seed': LaunchConfiguration('seed'),
            'rviz': LaunchConfiguration('rviz'),
            'slam_mode': 'false',
            **home,
        }.items())
    mission = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(wh_launch),
        launch_arguments={'map': LaunchConfiguration('map'),
                          'crates': LaunchConfiguration('crates'),
                          'fork': 'false', **home}.items())
    # Scoped: sim.launch.py's launch arguments (crates, home_x, ...) must not leak into
    # the mission's include, which declares arguments with the same names.
    return LaunchDescription(args + [GroupAction([sim], scoped=True), mission])
