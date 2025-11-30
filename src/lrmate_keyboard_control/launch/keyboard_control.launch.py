# SPDX-FileCopyrightText: 2025
# SPDX-License-Identifier: Apache-2.0

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import (
    Command,
    FindExecutable,
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    declared_arguments = [
        DeclareLaunchArgument(
            "robot_model",
            default_value="lrmate200id",
            description="The robot model to visualize",
            choices=["lrmate200id", "lrmate200id7l"],
        )
    ]
    robot_model = LaunchConfiguration("robot_model")

    # Robot description
    description_file = PathJoinSubstitution(
        [
            FindPackageShare("fanuc_lrmate_description"),
            "robot",
            PythonExpression(["'", robot_model, ".urdf.xacro'"]),
        ]
    )

    robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),
            " ",
            description_file,
        ]
    )

    # RViz configuration
    rviz_file = os.path.join(
        get_package_share_directory("fanuc_lrmate_description"),
        "rviz",
        "view_lrmate.rviz",
    )

    # Nodes
    keyboard_control_node = Node(
        package="lrmate_keyboard_control",
        executable="keyboard_control",
        name="keyboard_control",
        output="screen",
        prefix="xterm -e",  # Run in separate terminal window
    )
    
    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="both",
        parameters=[{"robot_description": robot_description_content}],
    )
    
    # Joint state publisher to relay commands from keyboard control
    joint_state_relay_node = Node(
        package="joint_state_publisher",
        executable="joint_state_publisher",
        name="joint_state_publisher",
        parameters=[{
            "source_list": ["/joint_commands"],
            "rate": 50,
        }],
    )
    
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        arguments=["--display-config", rviz_file],
    )

    nodes_to_start = [
        robot_state_publisher_node,
        joint_state_relay_node,
        keyboard_control_node,
        rviz_node,
    ]

    return LaunchDescription(declared_arguments + nodes_to_start)
