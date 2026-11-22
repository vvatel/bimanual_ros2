from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    namespace = LaunchConfiguration("namespace")
    apriltag_config = LaunchConfiguration("apriltag_config")

    return LaunchDescription([
        DeclareLaunchArgument(
            "namespace",
            default_value="front_camera_optical_frame",
            description="Namespace for all camera topics"
        ),
        DeclareLaunchArgument(
            "apriltag_config",
            default_value=PathJoinSubstitution([FindPackageShare("biman_launch"), "config", "apriltag.yaml"]),
            description="apriltag_ros parameter file"
        ),

        # /frontvideostream (H.264) -> translated_img (mono8), translated_img/compressed, camera_info
        Node(
            package="image_processing",
            executable="image_translating_node",
            namespace=namespace,
            parameters=[{"scale": 1.0}]
        ),

        # translated_img + camera_info -> image_rect (undistorted)
        Node(
            package="image_proc",
            executable="rectify_node",
            namespace=namespace,
            remappings=[("image", "translated_img")],
        ),

        # image_rect + camera_info -> detections, and a TF per detected tag
        Node(
            package="apriltag_ros",
            executable="apriltag_node",
            namespace=namespace,
            parameters=[apriltag_config],
        ),
    ])
