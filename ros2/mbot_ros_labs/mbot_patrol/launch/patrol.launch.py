"""Event 2 Level 2 / 3: patrol the AprilTags on the saved Level 1 map.

  ros2 launch mbot_patrol patrol.launch.py level:=2 map:=/path/arena.yaml tags:=/path/arena_tags.yaml

Starts map_server (+ lifecycle manager), localization_node, navigation_node,
controller_node and the patrol node.
  level:=2  robot starts at the Level 1 start; patrol sets the initial pose there.
  level:=3  robot starts anywhere; localization_node runs global localization and the
            patrol turns in place until /localized, then patrols.
Home (where it returns, and the Level 2 initial pose) is home_x/home_y/home_theta,
by default the map origin, which is the Level 1 start for a map made with slam_node.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    level = LaunchConfiguration('level')
    args = [
        DeclareLaunchArgument('level', default_value='2', description='2 or 3'),
        DeclareLaunchArgument('map', description='saved Level 1 map .yaml (map_saver_cli)'),
        DeclareLaunchArgument('tags', description='Level 1 tag file (tag_recorder output)'),
        DeclareLaunchArgument('home_x', default_value='0.0'),
        DeclareLaunchArgument('home_y', default_value='0.0'),
        DeclareLaunchArgument('home_theta', default_value='0.0'),
        DeclareLaunchArgument('crate_mode', default_value='false',
                              description='tags are on crates (2p-1 / 2p = one crate): visit each '
                                          'crate once, from its face with the most room in front'),
        DeclareLaunchArgument('crate_standoff', default_value='0.22',
                              description='crate mode: m from the crate face to the robot centre '
                                          'for the 360 deg turn (min ~0.16: planner inflation)'),
    ]
    crate_mode = LaunchConfiguration('crate_mode')

    map_server = Node(
        package='nav2_map_server', executable='map_server', name='map_server', output='screen',
        parameters=[{'yaml_filename': LaunchConfiguration('map')}])
    lifecycle = Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_map_server', output='screen',
        parameters=[{'autostart': True}, {'node_names': ['map_server']}])
    localization = Node(
        package='mbot_slam', executable='localization_node', name='localization_node',
        output='screen',
        parameters=[{'publish_tf': True,
                     'global_localization': ParameterValue(
                         PythonExpression(["'", level, "' == '3'"]), value_type=bool)}])
    navigation = Node(
        package='mbot_nav', executable='navigation_node', name='navigation_node', output='screen',
        parameters=[{'pose_source': 'tf'}], condition=UnlessCondition(crate_mode))
    # Crate mode: plan on /map_nav (the map with the crates painted in, from patrol);
    # the lidar does not see crates
    navigation_crates = Node(
        package='mbot_nav', executable='navigation_node', name='navigation_node', output='screen',
        parameters=[{'pose_source': 'tf'}], remappings=[('/map', '/map_nav')],
        condition=IfCondition(crate_mode))
    controller = Node(
        package='mbot_nav', executable='controller_node', name='controller_node', output='screen',
        parameters=[{'use_localization': True}])
    patrol = Node(
        package='mbot_patrol', executable='patrol', name='patrol', output='screen',
        parameters=[{
            'tags_file': LaunchConfiguration('tags'),
            'start_mode': PythonExpression(["'global' if '", level, "' == '3' else 'initial_pose'"]),
            'home_x': ParameterValue(LaunchConfiguration('home_x'), value_type=float),
            'home_y': ParameterValue(LaunchConfiguration('home_y'), value_type=float),
            'home_theta': ParameterValue(LaunchConfiguration('home_theta'), value_type=float),
            'crate_mode': ParameterValue(crate_mode, value_type=bool),
            'crate_standoff': ParameterValue(LaunchConfiguration('crate_standoff'), value_type=float),
        }])

    return LaunchDescription(args + [map_server, lifecycle, localization, navigation,
                                     navigation_crates, controller, patrol])
