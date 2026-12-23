"""Event 3 mission on the saved map: pick up the green crates, stack them on the red ones.

  ros2 launch mbot_warehouse warehouse.launch.py map:=/path/arena.yaml crates:=/path/crates.yaml

Starts map_server (+ lifecycle manager), scan_mask (/scan -> /scan_masked: drops the
beams the fork / carried crate block), localization_node on /scan_masked,
navigation_node on /map_nav (the map + crates, published by warehouse), controller_node,
warehouse and, on the robot, fork_node (fork:=false in the simulator, which provides
the fork topics itself).
The robot starts at home (default the map origin = where the mapping run started).
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    args = [
        DeclareLaunchArgument('map', description='saved map .yaml from the mapping run'),
        DeclareLaunchArgument('crates', description='crate file (crate_recorder output)'),
        DeclareLaunchArgument('home_x', default_value='0.0'),
        DeclareLaunchArgument('home_y', default_value='0.0'),
        DeclareLaunchArgument('home_theta', default_value='0.0'),
        DeclareLaunchArgument('fork', default_value='true',
                              description='start fork_node (the servo); false in the simulator'),
    ]
    f = lambda name: ParameterValue(LaunchConfiguration(name), value_type=float)

    map_server = Node(
        package='nav2_map_server', executable='map_server', name='map_server', output='screen',
        parameters=[{'yaml_filename': LaunchConfiguration('map')}])
    lifecycle = Node(
        package='nav2_lifecycle_manager', executable='lifecycle_manager',
        name='lifecycle_manager_map_server', output='screen',
        parameters=[{'autostart': True}, {'node_names': ['map_server']}])
    scan_mask = Node(package='mbot_warehouse', executable='scan_mask', name='scan_mask',
                     output='screen')
    localization = Node(
        package='mbot_slam', executable='localization_node', name='localization_node',
        output='screen', parameters=[{'publish_tf': True}],
        remappings=[('/scan', '/scan_masked')])
    navigation = Node(
        package='mbot_nav', executable='navigation_node', name='navigation_node', output='screen',
        parameters=[{'pose_source': 'tf'}], remappings=[('/map', '/map_nav')])
    controller = Node(
        package='mbot_nav', executable='controller_node', name='controller_node', output='screen',
        parameters=[{'use_localization': True}])
    warehouse = Node(
        package='mbot_warehouse', executable='warehouse', name='warehouse', output='screen',
        parameters=[{'crates_file': LaunchConfiguration('crates'),
                     'home_x': f('home_x'), 'home_y': f('home_y'), 'home_theta': f('home_theta')}])
    fork = Node(package='mbot_warehouse', executable='fork_node', name='fork_node', output='screen',
                condition=IfCondition(LaunchConfiguration('fork')))

    return LaunchDescription(args + [map_server, lifecycle, scan_mask, localization, navigation,
                                     controller, warehouse, fork])
