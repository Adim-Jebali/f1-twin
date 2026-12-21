"""Visualisation RViz : piste de Monza + monoplace F1 générique (URDF) qui suit la TF map -> base_link."""
import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("f1_bringup")
    urdf = xacro.process_file(os.path.join(share, "urdf", "f1_car.urdf.xacro")).toxml()
    return LaunchDescription([
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": urdf}]),
        Node(package="rviz2", executable="rviz2", arguments=["-d", os.path.join(share, "rviz", "twin.rviz")]),
    ])
