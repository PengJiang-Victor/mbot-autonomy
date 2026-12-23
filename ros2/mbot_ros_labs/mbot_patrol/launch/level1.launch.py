"""Event 2 Level 1: explore + map, record AprilTags, sweep for unseen walls, return home.

  ros2 launch mbot_patrol level1.launch.py tags_out:=/path/to/arena_tags.yaml

Runs mbot_nav exploration.launch.py (slam_node, navigation, controller, exploration)
with return_home:=false, plus tag_recorder and tag_sweep (which sweeps for walls the
camera has not checked yet, then returns home).
With sweep:=false it is plain exploration (returns home itself) + tag_recorder.
Save the map with map_saver_cli when it reports LEVEL 1 DONE.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    explore_launch = os.path.join(get_package_share_directory('mbot_nav'), 'launch',
                                  'exploration.launch.py')
    sweep = LaunchConfiguration('sweep')

    args = [
        DeclareLaunchArgument('sweep', default_value='true',
                              description='look around at frontier goals + sweep unseen walls'),
        DeclareLaunchArgument('tags_out', default_value='recorded_tags.yaml',
                              description='tag file to write (relative = current dir)'),
        DeclareLaunchArgument('expected_tags', default_value='4'),
        DeclareLaunchArgument('look_around', default_value='false',
                              description='turn toward unseen walls at every frontier goal '
                                          '(more turning; the sweep alone is usually enough)'),
        DeclareLaunchArgument('spin_at_waypoints', default_value='false',
                              description='while exploring, spin 360 deg (rtr.spin_vel, 0.8 rad/s) '
                                          'at the start and at every frontier goal. When on, '
                                          'exploration does not stop for dead ends'),
        DeclareLaunchArgument('publish_surface_only', default_value='false',
                              description='publish /map with thin walls (wall cells not next to free space removed); the saved map is then thin too. SLAM keeps its full map internally'),
        DeclareLaunchArgument('map_out', default_value='',
                              description="save the map here when done (map_saver_cli -f), '' = don't"),
        DeclareLaunchArgument('refine', default_value='true',
                              description='visit far-only tags up close before returning home'),
        DeclareLaunchArgument('crate_mode', default_value='false',
                              description='tags are on crates (2p-1 / 2p = one crate): record '
                                          'one entry per crate; expected_tags then counts crates'),
        DeclareLaunchArgument('view_range', default_value='1.0',
                              description='m; tag detection range of the real camera'),
        DeclareLaunchArgument('dead_ends', default_value='true',
                              description='while exploring, drive down every dead end (corridor or '
                                          'alcove up to corridor_width wide, closed at the end) '
                                          'within 2.5 m and face its end wall; the rest after '
                                          'exploring. Needs spin_at_waypoints:=false to happen '
                                          'during exploration'),
        DeclareLaunchArgument('wall_sweep', default_value='false',
                              description='after exploration and the dead ends, also drive to a '
                                          'viewpoint facing every wall the camera has not seen '
                                          '(turns at the end of each of those paths). false = '
                                          'dead ends only'),
        DeclareLaunchArgument('corridors_only', default_value='false',
                              description='sweep only unseen walls in narrow spaces (corridors, '
                                          'alcoves, dead ends), not open walls'),
        DeclareLaunchArgument('corridor_width', default_value='0.7',
                              description='m; with corridors_only, gaps up to this wide count '
                                          'as corridors'),
    ]

    explore_sweep = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(explore_launch),
        # dead_ends: exploration has to stop at its goals for tag_sweep (look-around
        # requests), and wait long enough for the detours
        launch_arguments={'look_around': PythonExpression([
                              "'true' if '", LaunchConfiguration('look_around'), "' == 'true' or '",
                              LaunchConfiguration('dead_ends'), "' == 'true' else 'false'"]),
                          'look_around_timeout': PythonExpression([
                              "'240.0' if '", LaunchConfiguration('dead_ends'),
                              "' == 'true' else '30.0'"]),
                          'return_home': 'false',
                          'spin_at_waypoints': LaunchConfiguration('spin_at_waypoints'),
                          'publish_surface_only': LaunchConfiguration('publish_surface_only'),
                          # crate mode: plan on the recorder's /map_nav (crates painted in)
                          'nav_map': PythonExpression(["'/map_nav' if '",
                                                       LaunchConfiguration('crate_mode'),
                                                       "' == 'true' else '/map'"])}.items(),
        condition=IfCondition(sweep))
    explore_plain = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(explore_launch),
        launch_arguments={'spin_at_waypoints': LaunchConfiguration('spin_at_waypoints'),
                          'publish_surface_only': LaunchConfiguration('publish_surface_only'),
                          'nav_map': PythonExpression(["'/map_nav' if '",
                                                       LaunchConfiguration('crate_mode'),
                                                       "' == 'true' else '/map'"])}.items(),
        condition=UnlessCondition(sweep))

    recorder = Node(
        package='mbot_patrol', executable='tag_recorder', name='tag_recorder', output='screen',
        parameters=[{'output_file': LaunchConfiguration('tags_out'),
                     'crate_mode': ParameterValue(LaunchConfiguration('crate_mode'), value_type=bool)}])

    tag_sweep = Node(
        package='mbot_patrol', executable='tag_sweep', name='tag_sweep', output='screen',
        parameters=[{'expected_tags': ParameterValue(LaunchConfiguration('expected_tags'),
                                                     value_type=int),
                     'view_range': ParameterValue(LaunchConfiguration('view_range'),
                                                  value_type=float),
                     'refine': ParameterValue(LaunchConfiguration('refine'), value_type=bool),
                     'dead_ends': ParameterValue(LaunchConfiguration('dead_ends'), value_type=bool),
                     'look_turns': ParameterValue(LaunchConfiguration('look_around'), value_type=bool),
                     'wall_sweep': ParameterValue(LaunchConfiguration('wall_sweep'), value_type=bool),
                     'sweep_narrow_only': ParameterValue(LaunchConfiguration('corridors_only'),
                                                         value_type=bool),
                     'narrow_width': ParameterValue(LaunchConfiguration('corridor_width'),
                                                    value_type=float),
                     'map_out': ParameterValue(LaunchConfiguration('map_out'), value_type=str)}],
        condition=IfCondition(sweep))

    return LaunchDescription(args + [explore_sweep, explore_plain, recorder, tag_sweep])
