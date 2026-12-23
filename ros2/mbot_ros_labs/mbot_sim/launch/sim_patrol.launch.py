"""Simulator + Event 2 Level 2 / 3 patrol (mbot_patrol patrol.launch.py).

  # Level 2: start at START
  ros2 launch mbot_sim sim_patrol.launch.py level:=2 map:=<saved map .yaml> tags:=<Level 1 tags .yaml>
  # Level 3: start somewhere else
  ros2 launch mbot_sim sim_patrol.launch.py level:=3 map:=... tags:=... start_x:=1.6 start_y:=1.2 start_theta:=2.0

The saved map must come from a Level 1 run that started at the world's START (0, 0, 0)
(sim_exploration does), so its map frame is the world frame (slam_mode:=false).
The judge scores the return against START.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    sim_launch = os.path.join(get_package_share_directory('mbot_sim'), 'launch', 'sim.launch.py')
    patrol_launch = os.path.join(get_package_share_directory('mbot_patrol'), 'launch',
                                 'patrol.launch.py')
    default_world = os.path.join(get_package_share_directory('mbot_sim'), 'worlds', 'arena.yaml')

    args = [
        DeclareLaunchArgument('level', default_value='2'),
        DeclareLaunchArgument('map', description='saved Level 1 map .yaml'),
        DeclareLaunchArgument('tags', description='Level 1 tag file'),
        DeclareLaunchArgument('world', default_value=default_world),
        DeclareLaunchArgument('start_x', default_value='0.0'),
        DeclareLaunchArgument('start_y', default_value='0.0'),
        DeclareLaunchArgument('start_theta', default_value='0.0'),
        DeclareLaunchArgument('seed', default_value='-1'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('crate_mode', default_value='false'),
        DeclareLaunchArgument('crate_standoff', default_value='0.22'),
        # Sim world contents. world_tags '' = <world>_tags.yaml (the wall tags);
        # for crate mode e.g. world_tags:=none world_crates:=<crate file>
        DeclareLaunchArgument('world_tags', default_value=''),
        DeclareLaunchArgument('world_crates', default_value='none'),
    ]
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(sim_launch),
        launch_arguments={
            'world': LaunchConfiguration('world'),
            'start_x': LaunchConfiguration('start_x'),
            'start_y': LaunchConfiguration('start_y'),
            'start_theta': LaunchConfiguration('start_theta'),
            'seed': LaunchConfiguration('seed'),
            'rviz': LaunchConfiguration('rviz'),
            'slam_mode': 'false',                       # map frame = world frame
            'home_x': '0.0', 'home_y': '0.0', 'home_theta': '0.0',   # judge: return to START
            # The true tags: <world>_tags.yaml. Must be set explicitly, or the sim would
            # inherit this file's own tags:= (the patrol's Level 1 recording).
            'tags': LaunchConfiguration('world_tags'),
            'crates': LaunchConfiguration('world_crates'),
        }.items())
    patrol = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(patrol_launch),
        launch_arguments={'level': LaunchConfiguration('level'),
                          'map': LaunchConfiguration('map'),
                          'tags': LaunchConfiguration('tags'),
                          'crate_mode': LaunchConfiguration('crate_mode'),
                          'crate_standoff': LaunchConfiguration('crate_standoff')}.items())
    # Scoped: sim.launch.py's arguments must not leak into the patrol's include.
    return LaunchDescription(args + [GroupAction([sim], scoped=True), patrol])
