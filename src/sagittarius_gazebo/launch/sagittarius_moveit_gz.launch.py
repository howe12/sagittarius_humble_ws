#!/usr/bin/env python3
"""
Gazebo Harmonic + MoveIt 启动文件
使用 ros_gz_sim 集成 MoveIt 和 Gazebo
"""

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # 启动参数
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    robot_name = LaunchConfiguration('robot_name', default='sgr532')
    
    # 1. 启动 Gazebo
    gz_sim = ExecuteProcess(
        cmd=['gz', 'sim', '-r', '-v', '4'],
        output='screen',
        shell=True
    )
    
    # 2. 生成 URDF
    generate_urdf = ExecuteProcess(
        cmd=['bash', '-c',
             'xacro /home/leo/sagittarius_humble_ws/src/Sag_Bringup/sagittarius_descriptions/urdf/sgr532.urdf.xacro '
             'robot_name:=sgr532 device_type:=gazebo > /tmp/sgr532_gazebo.urdf'],
        output='screen'
    )
    
    # 3. robot_state_publisher
    rsp_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[{
            'robot_description': '/tmp/sgr532_gazebo.urdf',
            'use_sim_time': use_sim_time,
        }],
        output='screen'
    )
    
    # 4. ros2_control_node
    controller_manager_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[{
            'robot_description': '/tmp/sgr532_gazebo.urdf',
            'use_sim_time': use_sim_time,
        }],
        output='screen'
    )
    
    # 5. 启动控制器
    spawner_arm = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['arm_controller'],
        output='screen'
    )
    
    spawner_gripper = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['gripper_controller'],
        output='screen'
    )
    
    spawner_joint_state = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster'],
        output='screen'
    )
    
    # 6. MoveIt move_group
    move_group_node = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        name='move_group',
        parameters=[{
            'use_sim_time': use_sim_time,
        }],
        output='screen'
    )
    
    return LaunchDescription([
        # 启动参数
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('robot_name', default_value='sgr532'),
        
        # 启动 Gazebo
        gz_sim,
        
        # 生成 URDF
        generate_urdf,
        
        # 延时启动节点
        TimerAction(
            period=3.0,
            actions=[rsp_node]
        ),
        
        TimerAction(
            period=5.0,
            actions=[controller_manager_node]
        ),
        
        TimerAction(
            period=7.0,
            actions=[spawner_joint_state, spawner_arm, spawner_gripper]
        ),
        
        TimerAction(
            period=10.0,
            actions=[move_group_node]
        ),
    ])
