"""Hand B in RViz: Schieberegler je Finger (joint_state_publisher_gui), Mimic-Gelenke laufen mit."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    d = get_package_share_directory("hand_b_description")
    with open(os.path.join(d, "urdf", "hand_b.urdf"), encoding="utf-8", newline="
") as f:
        urdf = f.read()
    return LaunchDescription([
        Node(package="robot_state_publisher", executable="robot_state_publisher", parameters=[{"robot_description": urdf}]),
        Node(package="joint_state_publisher_gui", executable="joint_state_publisher_gui"),
        Node(package="rviz2", executable="rviz2", arguments=["-d", os.path.join(d, "rviz", "hand_b.rviz")]),
    ])
