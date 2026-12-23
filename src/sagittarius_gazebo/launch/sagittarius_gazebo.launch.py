#!/usr/bin/env python3
"""
Sagittarius Arm Gazebo Simulation Launch File (Simplified)
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import os


def generate_launch_description():
    # Package paths
    pkg_name = 'sagittarius_gazebo'
    
    # URDF file (pre-generated, without ros2_control)
    urdf_file = '/tmp/sgr532_gazebo.urdf'
    
    # Launch arguments
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    
    # Generate Gazebo-compatible URDF
    generate_urdf = ExecuteProcess(
        cmd=['bash', '-c', 
             'source /opt/ros/humble/setup.bash && '
             'source /home/leo/sagittarius_humble_ws/install/setup.bash && '
             'xacro /home/leo/sagittarius_humble_ws/src/Sag_Bringup/sagittarius_descriptions/urdf/sgr532.urdf.xacro device_type:=simulation 2>/dev/null | '
             'sed "/<ros2_control/,/<\\/ros2_control>/d" > /tmp/sgr532_gazebo.urdf'],
        output='screen'
    )
    
    # Robot state publisher params file
    rsp_params_content = '''robot_state_publisher:
  ros__parameters:
    use_sim_time: true
    robot_description_file: "/tmp/sgr532_gazebo.urdf"
'''
    write_rsp_params = ExecuteProcess(
        cmd=['bash', '-c', f'echo "{rsp_params_content}" > /tmp/rsp_gazebo.yaml'],
        output='screen'
    )
    
    # Robot state publisher
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=['/tmp/rsp_gazebo.yaml']
    )
    
    # Joint state publisher GUI
    joint_state_publisher_gui = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='joint_state_publisher_gui',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}]
    )
    
    # Gazebo launch
    gazebo_launch = IncludeLaunchDescription(
        '/opt/ros/humble/share/gazebo_ros/launch/gazebo.launch.py',
        {'world': '/opt/ros/humble/share/gazebo_ros/worlds/empty.world'}
    )
    
    # Spawn entity
    spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-entity', 'sgr532', '-topic', 'robot_description'],
        output='screen'
    )
    
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true', description='Use sim time'),
        
        generate_urdf,
        write_rsp_params,
        
        TimerAction(
            period=2.0,
            actions=[
                robot_state_publisher_node,
                gazebo_launch,
            ]
        ),
        
        TimerAction(
            period=5.0,
            actions=[spawn_entity]
        ),
        
        joint_state_publisher_gui,
    ])
