from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    slam_node = Node(
        package='mbot_slam',
        executable='slam_node',
        name='slam_node',
        output='screen',
        parameters=[{'publish_surface_only': ParameterValue(
            LaunchConfiguration('publish_surface_only'), value_type=bool)}]
    )

    navigation_node = Node(
        package='mbot_nav',
        executable='navigation_node',
        name='navigation_node',
        output='screen',
        parameters=[{'pose_source': 'tf'}],
        # Map the planner uses; /map_nav = map + obstacles the lidar can't see (crates)
        remappings=[('/map', LaunchConfiguration('nav_map'))]
    )

    controller_node = Node(
        package='mbot_nav',
        executable='controller_node',
        name='controller_node',
        output='screen',
        parameters=[{'use_localization': True}]
    )

    exploration_node = Node(
        package='mbot_nav',
        executable='exploration_node',
        name='exploration_node',
        output='screen',
        parameters=[{
            'look_around': ParameterValue(LaunchConfiguration('look_around'), value_type=bool),
            'return_home': ParameterValue(LaunchConfiguration('return_home'), value_type=bool),
            'spin_at_waypoints': ParameterValue(LaunchConfiguration('spin_at_waypoints'), value_type=bool),
            'look_around_timeout': ParameterValue(LaunchConfiguration('look_around_timeout'), value_type=float),
        }]
    )

    return LaunchDescription([
        DeclareLaunchArgument('look_around', default_value='false',
                              description='ask mbot_patrol tag_sweep to look around at each frontier goal'),
        DeclareLaunchArgument('look_around_timeout', default_value='30.0',
                              description='s to wait for a look-around before exploring on'),
        DeclareLaunchArgument('nav_map', default_value='/map',
                              description='map topic navigation_node plans on'),
        DeclareLaunchArgument('return_home', default_value='true',
                              description='false: publish /exploration_done instead of returning home'),
        DeclareLaunchArgument('spin_at_waypoints', default_value='false',
                              description='while exploring, spin 360 deg (60 deg steps) at the start and at every frontier goal'),
        DeclareLaunchArgument('publish_surface_only', default_value='false',
                              description='publish /map with thin walls (wall cells not next to free space removed); the saved map is then thin too. SLAM keeps its full map internally'),
        slam_node,
        navigation_node,
        controller_node,
        exploration_node,
    ])
