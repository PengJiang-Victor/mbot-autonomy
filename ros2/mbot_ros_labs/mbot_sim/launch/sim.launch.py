"""MBot 2D simulator (+ RViz). Replaces the robot; run the rest of the stack on top.

  ros2 launch mbot_sim sim.launch.py world:=/path/to/map.yaml start_x:=0.0 start_y:=0.0
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    default_world = os.path.join(get_package_share_directory('mbot_sim'), 'worlds', 'arena.yaml')
    default_rviz = os.path.join(get_package_share_directory('mbot_sim'), 'rviz', 'sim.rviz')

    args = [
        DeclareLaunchArgument('world', default_value=default_world,
                              description='map_server-style .yaml used as the simulated world'),
        DeclareLaunchArgument('start_x', default_value='0.0'),
        DeclareLaunchArgument('start_y', default_value='0.0'),
        DeclareLaunchArgument('start_theta', default_value='0.0', description='radians'),
        DeclareLaunchArgument('slam_mode', default_value='true',
                              description='true: map frame = start pose (SLAM / exploration). '
                                          'false: map frame = world frame (localization on the world map)'),
        DeclareLaunchArgument('tags', default_value='',
                              description="AprilTag file; '' = <world>_tags.yaml if it exists, 'none' = no tags"),
        DeclareLaunchArgument('judge', default_value='true', description='score the Event 2 patrol'),
        DeclareLaunchArgument('home_x', default_value='nan', description='judge home; nan = start pose'),
        DeclareLaunchArgument('home_y', default_value='nan'),
        DeclareLaunchArgument('home_theta', default_value='nan'),
        DeclareLaunchArgument('seed', default_value='-1', description='noise seed, -1 = random'),
        # Event 3 (warehouse)
        DeclareLaunchArgument('crates', default_value='none',
                              description="crate file (worlds/arena_crates.yaml); 'none' = no crates"),
        DeclareLaunchArgument('crate_jitter_pos', default_value='0.0', description='m, +- per crate'),
        DeclareLaunchArgument('crate_jitter_yaw_deg', default_value='0.0'),
        DeclareLaunchArgument('shuffle_pairs', default_value='false'),
        DeclareLaunchArgument('tag_min_range', default_value='0.04', description='m, camera -> tag'),
        DeclareLaunchArgument('tag_pos_noise', default_value='0.01', description='m'),
        DeclareLaunchArgument('tag_rot_noise_deg', default_value='2.0'),
        DeclareLaunchArgument('tag_noise_scales_with_distance', default_value='false',
                              description='true: tag_pos_noise is at 1 m and scales with distance'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('rviz_config', default_value=default_rviz),
    ]

    sim = Node(
        package='mbot_sim',
        executable='sim_node',
        name='mbot_sim',
        output='screen',
        parameters=[{
            'world_yaml':  LaunchConfiguration('world'),
            'start_x':     ParameterValue(LaunchConfiguration('start_x'), value_type=float),
            'start_y':     ParameterValue(LaunchConfiguration('start_y'), value_type=float),
            'start_theta': ParameterValue(LaunchConfiguration('start_theta'), value_type=float),
            'slam_mode':   ParameterValue(LaunchConfiguration('slam_mode'), value_type=bool),
            'tags_yaml':   ParameterValue(LaunchConfiguration('tags'), value_type=str),
            'judge':       ParameterValue(LaunchConfiguration('judge'), value_type=bool),
            'home_x':      ParameterValue(LaunchConfiguration('home_x'), value_type=float),
            'home_y':      ParameterValue(LaunchConfiguration('home_y'), value_type=float),
            'home_theta':  ParameterValue(LaunchConfiguration('home_theta'), value_type=float),
            'seed':        ParameterValue(LaunchConfiguration('seed'), value_type=int),
            'crates_yaml': ParameterValue(LaunchConfiguration('crates'), value_type=str),
            'crate_jitter_pos': ParameterValue(LaunchConfiguration('crate_jitter_pos'), value_type=float),
            'crate_jitter_yaw_deg': ParameterValue(LaunchConfiguration('crate_jitter_yaw_deg'),
                                                   value_type=float),
            'shuffle_pairs': ParameterValue(LaunchConfiguration('shuffle_pairs'), value_type=bool),
            'tag_min_range': ParameterValue(LaunchConfiguration('tag_min_range'), value_type=float),
            'tag_pos_noise': ParameterValue(LaunchConfiguration('tag_pos_noise'), value_type=float),
            'tag_rot_noise_deg': ParameterValue(LaunchConfiguration('tag_rot_noise_deg'), value_type=float),
            'tag_noise_scales_with_distance': ParameterValue(
                LaunchConfiguration('tag_noise_scales_with_distance'), value_type=bool),
        }],
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', LaunchConfiguration('rviz_config')],
        condition=IfCondition(LaunchConfiguration('rviz')),
        output='log',
    )

    return LaunchDescription(args + [sim, rviz])
