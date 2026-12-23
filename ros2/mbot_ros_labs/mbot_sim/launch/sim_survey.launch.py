"""Simulator + Event 3 mapping run (mbot_warehouse survey.launch.py, autonomous mode):
exploration + camera coverage sweep with SLAM, crate_recorder writing the crate file.

  ros2 launch mbot_sim sim_survey.launch.py crates_out:=/tmp/crates.yaml map_out:=/tmp/arena3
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
    survey = os.path.join(get_package_share_directory('mbot_warehouse'), 'launch',
                          'survey.launch.py')
    args = [
        DeclareLaunchArgument('world', default_value=os.path.join(share, 'worlds', 'arena.yaml')),
        DeclareLaunchArgument('world_crates',
                              default_value=os.path.join(share, 'worlds', 'arena_crates.yaml')),
        DeclareLaunchArgument('crate_jitter_pos', default_value='0.0'),
        DeclareLaunchArgument('crate_jitter_yaw_deg', default_value='0.0'),
        DeclareLaunchArgument('crates_out', default_value='crates.yaml'),
        DeclareLaunchArgument('map_out', default_value=''),
        DeclareLaunchArgument('seed', default_value='-1'),
        DeclareLaunchArgument('rviz', default_value='true'),
    ]
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(sim_launch),
        launch_arguments={
            'world': LaunchConfiguration('world'),
            'tags': 'none',
            'crates': LaunchConfiguration('world_crates'),
            'crate_jitter_pos': LaunchConfiguration('crate_jitter_pos'),
            'crate_jitter_yaw_deg': LaunchConfiguration('crate_jitter_yaw_deg'),
            'tag_pos_noise': '0.008',
            'tag_rot_noise_deg': '1.5',
            'tag_noise_scales_with_distance': 'true',
            'seed': LaunchConfiguration('seed'),
            'rviz': LaunchConfiguration('rviz'),
            'slam_mode': 'true',
        }.items())
    rec = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(survey),
        launch_arguments={'mode': 'auto',
                          'crates_out': LaunchConfiguration('crates_out'),
                          'map_out': LaunchConfiguration('map_out')}.items())
    # Scoped: sim.launch.py's launch arguments (crates, home_x, ...) must not leak into
    # the mission's include, which declares arguments with the same names.
    return LaunchDescription(args + [GroupAction([sim], scoped=True), rec])
