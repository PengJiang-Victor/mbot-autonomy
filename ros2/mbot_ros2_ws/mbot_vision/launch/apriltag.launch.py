from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessStart
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    camera_config = PathJoinSubstitution([
        FindPackageShare('mbot_vision'),
        'config',
        'camera.yaml'
    ])

    apriltag_config = PathJoinSubstitution([
        FindPackageShare('mbot_vision'),
        'config',
        LaunchConfiguration('tag_config')
    ])

    composed = LaunchConfiguration('composed')

    # image_transport publishes /image_rect in every installed format (compressed,
    # compressedDepth, theora, zstd) and encodes each frame for any that has a subscriber.
    # `ros2 bag record -a` subscribes to all of them: compressedDepth fails on every rgb8
    # frame (error spam) and the others JPEG/video-encode every frame inside the vision
    # process. Only raw is needed (apriltag reads raw; /camera/image_raw/compressed from
    # the camera is there for remote viewing). Add 'image_transport/compressed' if needed.
    rectify_params = {'image_rect.enable_pub_plugins': ['image_transport/raw']}

    # ---------------------------------------------------------------- composed (default)
    # Camera, rectification and AprilTag detection as components of ONE process, with
    # intra-process communication: the images go from node to node in memory instead of
    # over DDS. Run as three processes, apriltag_node received only 1-3 of every 10
    # rectified images (~900 KB each) once the robot was busy (bag event3p1: /detections
    # at ~1.7 Hz with the camera at 10.8 Hz), so tag steps timed out. Other processes
    # (rosbag, foxglove, RViz) still get every topic over DDS as before.
    # component_container_mt: the detector runs on its own thread, not blocking the camera.
    container = ComposableNodeContainer(
        name='vision_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container_mt',
        output='screen',
        condition=IfCondition(composed),
        composable_node_descriptions=[
            ComposableNode(
                package='camera_ros',
                plugin='camera::CameraNode',
                name='camera',
                parameters=[camera_config],
                extra_arguments=[{'use_intra_process_comms': True}],
            ),
            ComposableNode(
                package='image_proc',
                plugin='image_proc::RectifyNode',
                name='rectify_node',
                parameters=[rectify_params],
                remappings=[
                    ('image', '/camera/image_raw'),
                    ('camera_info', '/camera/camera_info')
                ],
                extra_arguments=[{'use_intra_process_comms': True}],
            ),
            ComposableNode(
                package='apriltag_ros',
                plugin='AprilTagNode',
                name='apriltag_node',
                parameters=[apriltag_config],
                remappings=[
                    ('image_rect', '/image_rect'),
                    ('camera_info', '/camera/camera_info')
                ],
                extra_arguments=[{'use_intra_process_comms': True}],
            ),
        ],
    )

    # ---------------------------------------------------------------- separate (composed:=false)
    # The previous setup: three processes, started one after the other.
    # 1. Define the camera node (the root of the pipeline)
    camera_node = Node(
        package='camera_ros',
        executable='camera_node',
        name='camera',
        parameters=[camera_config],
        output='screen',
        condition=UnlessCondition(composed),
    )

    # 2. Define the image rectification node
    rectify_node = Node(
        package='image_proc',
        executable='rectify_node',
        name='rectify_node',
        parameters=[rectify_params],
        remappings=[
            ('image', '/camera/image_raw'),
            ('camera_info', '/camera/camera_info')
        ],
        output='screen'
    )

    # 3. Define the AprilTag detection node
    apriltag_node = Node(
        package='apriltag_ros',
        executable='apriltag_node',
        name='apriltag_node',
        parameters=[apriltag_config],
        remappings=[
            ('image_rect', '/image_rect'),
            ('camera_info', '/camera/camera_info')
        ],
        output='screen'
    )

    return LaunchDescription([
        # Tag sizes file in mbot_vision/config. The default holds the competition tags
        # (90 mm / 18 mm nested, Events 2 and 3); tags_event3.yaml is identical.
        DeclareLaunchArgument('tag_config', default_value='tags_custom48h12.yaml'),
        DeclareLaunchArgument('composed', default_value='true',
                              description='true: camera, rectify and apriltag in one process '
                                          '(images passed in memory); false: three processes'),
        container,
        camera_node,

        # This outer handler waits for the camera_node to start
        RegisterEventHandler(
            condition=UnlessCondition(composed),
            event_handler=OnProcessStart(
                target_action=camera_node,
                on_start=[
                    rectify_node,

                    # This inner handler waits for the rectify_node to start
                    RegisterEventHandler(
                        event_handler=OnProcessStart(
                            target_action=rectify_node,
                            on_start=[apriltag_node]
                        )
                    )
                ]
            )
        )
    ])
