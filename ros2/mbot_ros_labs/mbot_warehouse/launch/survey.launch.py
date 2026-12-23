"""Event 3 mapping run: build the map and record the crates (crate_recorder).

  # drive it yourself (teleop) while SLAM + the crate recorder run (recommended: the
  # lidar cannot see crates, so autonomous exploration may bump into them):
  ros2 launch mbot_warehouse survey.launch.py mode:=manual crates_out:=/path/crates.yaml
  # or autonomous: frontier exploration + camera coverage sweep (Event 2 Level 1 style),
  # planning around the crates found so far (crate_map -> /map_nav)
  ros2 launch mbot_warehouse survey.launch.py mode:=auto crates_out:=... map_out:=/path/arena

Start the robot at START (the map frame = the start pose; the mission starts there too).
Manual mode: save the map yourself when done:
  ros2 run nav2_map_server map_saver_cli -f /path/arena --free 0.15
Check the crate file (8 crates) before the timed run. Every crate is recorded with
color UK (unknown): set the colors by hand in the file.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    mode = LaunchConfiguration('mode')
    args = [
        DeclareLaunchArgument('mode', default_value='manual', description='manual | auto'),
        DeclareLaunchArgument('crates_out', default_value='crates.yaml'),
        DeclareLaunchArgument('map_out', default_value='',
                              description="auto mode: save the map here when done, '' = don't"),
        DeclareLaunchArgument('view_range', default_value='1.0',
                              description='auto mode: m, camera range for the coverage sweep'),
        DeclareLaunchArgument('publish_surface_only', default_value='false',
                              description='publish /map with thin walls (wall cells not next to free space removed); the saved map is then thin too. SLAM keeps its full map internally'),
    ]
    auto = IfCondition(PythonExpression(["'", mode, "' == 'auto'"]))

    slam = Node(package='mbot_slam', executable='slam_node', name='slam_node', output='screen',
                parameters=[{'publish_surface_only': ParameterValue(
                    LaunchConfiguration('publish_surface_only'), value_type=bool)}])
    recorder = Node(
        package='mbot_warehouse', executable='crate_recorder', name='crate_recorder',
        output='screen',
        parameters=[{'output_file': LaunchConfiguration('crates_out')}])
    # Autonomous mode: like Event 2 Level 1 (frontier exploration, then a camera coverage
    # sweep, then home), except that the planner gets /map_nav: the SLAM map with the
    # crates found so far painted in (crate_map), since the lidar cannot see them.
    crate_map = Node(package='mbot_warehouse', executable='crate_map', name='crate_map',
                     output='screen', condition=auto)
    navigation = Node(
        package='mbot_nav', executable='navigation_node', name='navigation_node', output='screen',
        parameters=[{'pose_source': 'tf'}], remappings=[('/map', '/map_nav')], condition=auto)
    controller = Node(
        package='mbot_nav', executable='controller_node', name='controller_node', output='screen',
        parameters=[{'use_localization': True}], condition=auto)
    exploration = Node(
        package='mbot_nav', executable='exploration_node', name='exploration_node', output='screen',
        parameters=[{'look_around': False, 'return_home': False}], condition=auto)
    sweep = Node(
        package='mbot_patrol', executable='tag_sweep', name='tag_sweep', output='screen',
        parameters=[{'expected_tags': 99, 'refine': False,
                     'view_range': ParameterValue(LaunchConfiguration('view_range'), value_type=float),
                     'map_out': ParameterValue(LaunchConfiguration('map_out'), value_type=str)}],
        condition=auto)
    return LaunchDescription(args + [slam, recorder, crate_map, navigation, controller,
                                     exploration, sweep])
