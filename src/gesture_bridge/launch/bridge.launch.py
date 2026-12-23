#!/usr/bin/env python3
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='gesture_bridge',
            executable='gesture_bridge_node',
            name='gesture_bridge',
            output='screen',
            emulate_tty=True,
        ),
    ])
