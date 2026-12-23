"""Event 3 pick test: line up with / pick up the crate in front of the robot.

  ros2 launch mbot_warehouse pick_test.launch.py pair:=1
  ros2 launch mbot_warehouse pick_test.launch.py pair:=1 insert:=false     # line-up only
  ros2 launch mbot_warehouse pick_test.launch.py pair:=1 place:=2          # pick 1, stack it on 2

No map, localization or navigation: only warehouse (test_pick mode) and fork_node.
Needs the robot bringup (odometry TF, /gyrodom), the camera and apriltag_node running.
Place the robot 20-35 cm in front of a forkable face of the crate (the face with tag
2*pair-1), roughly facing it, fork fully down (fork_node reads its zero at startup).
With place:=q the camera must also see a face of crate q (either tag) from the start:
the robot picks up crate `pair`, drives to that face by odometry and stacks it there.

Tolerances (defaults = the warehouse node's):
  align_fork_error   m    aligned when the worst tine is this close to the tag's centre line
  align_heading_deg  deg  ... and the heading is within this
  align_along_tol    m    ... and the distance to the tag is this close to the target
  align_tries             align iterations before giving up
  max_fork_error     m    abort the insert (back out, re-align) above this tine error
  stop_x             m    insert ends when the tag is this far ahead of the axle
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    args = [
        DeclareLaunchArgument('pair', default_value='1', description='crate pair 1-4 (tag 2*pair-1)'),
        DeclareLaunchArgument('insert', default_value='true',
                              description='false: stop after the align (line-up only)'),
        DeclareLaunchArgument('hold', default_value='3.0', description='s holding the crate up'),
        DeclareLaunchArgument('place', default_value='0',
                              description='crate pair to stack the picked crate on; 0 = put it back down'),
        DeclareLaunchArgument('put_down', default_value='true',
                              description='put the crate back down after the hold'),
        DeclareLaunchArgument('fork', default_value='true',
                              description='start fork_node; false if it is already running'),
        DeclareLaunchArgument('align_fork_error', default_value='0.0035'),
        DeclareLaunchArgument('align_heading_deg', default_value='2.0'),
        DeclareLaunchArgument('align_along_tol', default_value='0.04'),
        DeclareLaunchArgument('align_tries', default_value='6'),
        DeclareLaunchArgument('max_fork_error', default_value='0.012'),
        DeclareLaunchArgument('stop_x', default_value='0.077',
                              description='BODY_FRONT + TAG_OFFSET + 0.008'),
    ]
    f = lambda name: ParameterValue(LaunchConfiguration(name), value_type=float)
    warehouse = Node(
        package='mbot_warehouse', executable='warehouse', name='warehouse', output='screen',
        parameters=[{
            'test_pick': ParameterValue(LaunchConfiguration('pair'), value_type=int),
            'test_insert': ParameterValue(LaunchConfiguration('insert'), value_type=bool),
            'test_hold': ParameterValue(LaunchConfiguration('hold'), value_type=float),
            'test_put_down': ParameterValue(LaunchConfiguration('put_down'), value_type=bool),
            'test_place': ParameterValue(LaunchConfiguration('place'), value_type=int),
            'align_fork_error': f('align_fork_error'),
            'align_heading_deg': f('align_heading_deg'),
            'align_along_tol': f('align_along_tol'),
            'align_tries': ParameterValue(LaunchConfiguration('align_tries'), value_type=int),
            'max_fork_error': f('max_fork_error'),
            'stop_x': f('stop_x'),
        }])
    fork = Node(package='mbot_warehouse', executable='fork_node', name='fork_node', output='screen',
                condition=IfCondition(LaunchConfiguration('fork')))
    return LaunchDescription(args + [warehouse, fork])
