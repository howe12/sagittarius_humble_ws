#!/usr/bin/env python3
"""
MoveIt + Gazebo 完整启动方案 v2
修复: 1) ros2_control 插件 2) mesh 绝对路径
"""

import os
import xacro
import re
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def get_robot_description():
    """获取带 ros2_control 插件 + 绝对路径 mesh 的 URDF"""
    pkg_name = 'sagittarius_descriptions'
    xacro_file = os.path.join(
        get_package_share_directory(pkg_name),
        'urdf', 'sgr532.urdf.xacro'
    )
    
    # 解析 xacro
    doc = xacro.process_file(xacro_file, mappings={'device_type': 'simulation'})
    robot_xml = doc.toxml()
    
    # 1. 移除旧的 ros2_control
    robot_xml = re.sub(r'<ros2_control.*?</ros2_control>', '', robot_xml, flags=re.DOTALL)
    
    # 2. 替换 package:// 为绝对路径 (Mesh 路径修复)
    robot_xml = robot_xml.replace(
        'package://sagittarius_descriptions/meshes',
        '/home/leo/sagittarius_humble_ws/src/Sag_Bringup/sagittarius_descriptions/meshes'
    )
    
    # 3. 添加 ros2_control 插件配置 (使用 find 命令)
    ros2_control_plugin = f'''
<!-- ros2_control 插件配置 -->
<ros2_control name="gazebo_ros2_control" type="system">
  <hardware>
    <plugin>gazebo_ros2_control/GazeboSystem</plugin>
  </hardware>
  <joint name="joint1">
    <command_interface name="effort"/>
    <state_interface name="position"/>
    <state_interface name="velocity"/>
  </joint>
  <joint name="joint2">
    <command_interface name="effort"/>
    <state_interface name="position"/>
    <state_interface name="velocity"/>
  </joint>
  <joint name="joint3">
    <command_interface name="effort"/>
    <state_interface name="position"/>
    <state_interface name="velocity"/>
  </joint>
  <joint name="joint4">
    <command_interface name="effort"/>
    <state_interface name="position"/>
    <state_interface name="velocity"/>
  </joint>
  <joint name="joint5">
    <command_interface name="effort"/>
    <state_interface name="position"/>
    <state_interface name="velocity"/>
  </joint>
  <joint name="joint6">
    <command_interface name="effort"/>
    <state_interface name="position"/>
    <state_interface name="velocity"/>
  </joint>
  <joint name="joint_gripper_left">
    <command_interface name="effort"/>
    <state_interface name="position"/>
    <state_interface name="velocity"/>
  </joint>
  <joint name="joint_gripper_right">
    <command_interface name="effort"/>
    <state_interface name="position"/>
    <state_interface name="velocity"/>
  </joint>
</ros2_control>

<!-- Gazebo 插件加载器 -->
<gazebo>
  <plugin name="gazebo_ros2_control" filename="libgazebo_ros2_control.so">
    <parameters>$(find sagittarius_humble_moveit)/config/ros2_controllers_gazebo.yaml</parameters>
  </plugin>
</gazebo>'''
    
    robot_xml = robot_xml.replace('</robot>', ros2_control_plugin + '\n</robot>')
    
    return robot_xml


def generate_launch_description():
    # 获取 URDF
    robot_description = get_robot_description()
    
    # Robot State Publisher
    rsp_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'robot_description': robot_description
        }]
    )
    
    # Gazebo server
    gazebo = ExecuteProcess(
        cmd=['gzserver', '-s', 'libgazebo_ros_factory.so', '-s', 'libgazebo_ros_init.so',
             '/opt/ros/humble/share/gazebo_ros/worlds/empty.world'],
        output='screen'
    )
    
    # Gazebo Client
    gazebo_client = ExecuteProcess(
        cmd=['gzclient'],
        output='screen',
        condition=IfCondition(LaunchConfiguration('gui', default='true'))
    )
    
    # Spawn Entity
    spawn = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-entity', 'sgr532', '-topic', '/robot_description', '-x', '0', '-y', '0', '-z', '0'],
        output='screen'
    )
    
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('gui', default_value='true'),
        
        # Gazebo
        gazebo,
        
        # Gazebo Client
        TimerAction(period=2.0, actions=[gazebo_client]),
        
        # Robot State Publisher
        rsp_node,
        
        # Spawn
        TimerAction(period=3.0, actions=[spawn]),
    ])
