"""Simulator + Event 2 Level 1 (mbot_patrol level1.launch.py): exploration with
look-arounds, AprilTag recording, sweep for unseen walls, return home.

  ros2 launch mbot_sim sim_exploration.launch.py [world:=...] [tags_out:=...] [sweep:=false]
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    sim_launch = os.path.join(get_package_share_directory('mbot_sim'), 'launch', 'sim.launch.py')
    level1_launch = os.path.join(get_package_share_directory('mbot_patrol'), 'launch',
                                 'level1.launch.py')
    default_world = os.path.join(get_package_share_directory('mbot_sim'), 'worlds', 'arena.yaml')

    args = [
        DeclareLaunchArgument('world', default_value=default_world),
        DeclareLaunchArgument('start_x', default_value='0.0'),
        DeclareLaunchArgument('start_y', default_value='0.0'),
        DeclareLaunchArgument('start_theta', default_value='0.0'),
        DeclareLaunchArgument('tags', default_value=''),
        DeclareLaunchArgument('seed', default_value='-1'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('sweep', default_value='true'),
        DeclareLaunchArgument('map_out', default_value='', description='save the map here when Level 1 is done'),
        DeclareLaunchArgument('crate_mode', default_value='false'),
        DeclareLaunchArgument('dead_ends', default_value='true',
                              description='drive down every dead-end corridor and face its end wall'),
        DeclareLaunchArgument('corridors_only', default_value='false',
                              description='sweep only unseen walls in corridors / alcoves'),
        DeclareLaunchArgument('corridor_width', default_value='0.7'),
        DeclareLaunchArgument('spin_at_waypoints', default_value='false'),
        DeclareLaunchArgument('world_crates', default_value='none',
                              description='crate file for the sim world (crate mode tests)'),
        DeclareLaunchArgument('tags_out', default_value='recorded_tags.yaml',
                              description='where the tag recorder writes (relative = current dir)'),
    ]

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(sim_launch),
        launch_arguments={
            'world': LaunchConfiguration('world'),
            'start_x': LaunchConfiguration('start_x'),
            'start_y': LaunchConfiguration('start_y'),
            'start_theta': LaunchConfiguration('start_theta'),
            'tags': LaunchConfiguration('tags'),
            'crates': LaunchConfiguration('world_crates'),
            'seed': LaunchConfiguration('seed'),
            'rviz': LaunchConfiguration('rviz'),
            'slam_mode': 'true',   # slam_node puts the map frame at the start pose
        }.items(),
    )

    level1 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(level1_launch),
        launch_arguments={
            'sweep': LaunchConfiguration('sweep'),
            'tags_out': LaunchConfiguration('tags_out'),
            'map_out': LaunchConfiguration('map_out'),
            'crate_mode': LaunchConfiguration('crate_mode'),
            'dead_ends': LaunchConfiguration('dead_ends'),
            'corridors_only': LaunchConfiguration('corridors_only'),
            'corridor_width': LaunchConfiguration('corridor_width'),
            'spin_at_waypoints': LaunchConfiguration('spin_at_waypoints'),
        }.items(),
    )

    # Scoped: sim.launch.py's arguments must not leak into level1's include.
    return LaunchDescription(args + [GroupAction([sim], scoped=True), level1])
