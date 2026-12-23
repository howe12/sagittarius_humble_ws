#!/usr/bin/env python3
"""
Simple Gazebo launch for Sagittarius Arm - just display the model
"""

import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node


def generate_launch_description():
    # URDF file
    urdf_file = '/tmp/sgr532_clean.urdf'
    
    # Robot state publisher - publish URDF to topic
    rsp_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        arguments=[urdf_file]
    )
    
    # Joint state publisher GUI
    jsp_gui = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        output='screen'
    )
    
    # Start Gazebo
    gazebo = ExecuteProcess(
        cmd=['gzserver', '/opt/ros/humble/share/gazebo_ros/worlds/empty.world'],
        output='screen'
    )
    
    # Launch GUI client
    gzclient = ExecuteProcess(
        cmd=['gzclient'],
        output='screen'
    )
    
    # Spawn robot in Gazebo
    spawn = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-entity', 'sgr532', '-topic', 'robot_description'],
        output='screen'
    )
    
    return LaunchDescription([
        rsp_node,
        jsp_gui,
        gazebo,
        TimerAction(
            period=3.0,
            actions=[gzclient]
        ),
        TimerAction(
            period=4.0,
            actions=[spawn]
        ),
    ])
