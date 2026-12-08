import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    urdf_path = os.path.join(get_package_share_directory("r1_description"), "urdf", "R1.urdf")
    with open(urdf_path) as f:
        robot_description = f.read()

    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="false", description="Also open RViz"),

        # /lowstate -> /joint_states (names from manipulation/r1_joints.py)
        Node(
            package="manipulation",
            executable="joint_states",
        ),

        # URDF + /joint_states -> /tf (moving joints) and /tf_static (fixed joints),
        # rooted at pelvis_link and ending in front_camera_optical_frame
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{"robot_description": robot_description}],
        ),

        Node(
            package="manipulation",
            executable="low_level_cmd"
        ),

        Node(
            package="manipulation",
            executable="joint_move"
        )
    ])
