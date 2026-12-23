"""
最小化 MoveIt 测试 - 只测试 OMPL 规划器
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder
import os


def generate_launch_description():
    # 使用 MoveItConfigsBuilder 加载配置
    moveit_config = MoveItConfigsBuilder(
        "sgr532", 
        package_name="sagittarius_humble_moveit"
    ).to_moveit_configs()

    # 获取参数字典
    params = moveit_config.to_dict()
    
    # 移除 ros2_controllers 相关的参数（避免加载两次）
    if 'moveit_controllers' in params:
        del params['moveit_controllers']

    # 1. Robot State Publisher - 发布 URDF
    robot_state_publisher_node = Node(
        name="robot_state_publisher",
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[moveit_config.robot_description],
    )

    # 2. Move Group Node - 核心规划器
    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[params],
    )

    # 3. RViz 节点 (使用默认配置)
    rviz_node = Node(
        name="rviz2",
        package="rviz2",
        executable="rviz2",
        output="log",
        parameters=[moveit_config.robot_description],
    )

    return LaunchDescription([
        robot_state_publisher_node,
        move_group_node,
        rviz_node,
    ])
