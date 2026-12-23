"""
最小化 MoveIt 测试 - 使用简化 URDF
"""
from launch import LaunchDescription
from launch_ros.actions import Node
import os


def generate_launch_description():
    # 使用源目录路径
    pkg_dir = "/home/leo/sagittarius_humble_ws/src/Sag_Moveit/sagittarius_humble_moveit"
    
    # 加载最小化 URDF
    urdf_file = os.path.join(pkg_dir, "config", "sgr532_minimal.urdf")
    
    # 加载最小化 SRDF  
    srdf_file = os.path.join(pkg_dir, "config", "sgr532_minimal.srdf")
    
    # 加载 OMPL 配置
    ompl_yaml = os.path.join(pkg_dir, "config", "ompl_planning.yaml")
    
    # 加载 joint limits
    joint_limits_yaml = os.path.join(pkg_dir, "config", "joint_limits.yaml")
    
    # 加载 kinematics
    kinematics_yaml = os.path.join(pkg_dir, "config", "kinematics.yaml")
    
    # 读取 URDF 和 SRDF
    with open(urdf_file, 'r') as f:
        robot_description = f.read()
    
    with open(srdf_file, 'r') as f:
        robot_description_semantic = f.read()
    
    # 1. Robot State Publisher
    rsp_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[{
            'robot_description': robot_description,
        }],
    )

    # 2. Move Group
    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        name="move_group",
        output="screen",
        parameters=[{
            'robot_description': robot_description,
            'robot_description_semantic': robot_description_semantic,
            'planning_pipeline': 'ompl',
            'planning_plugin': 'ompl_interface/OMPLPlanner',
        }, 
        ompl_yaml, 
        joint_limits_yaml],
    )

    # 3. RViz
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
    )

    return LaunchDescription([
        rsp_node,
        move_group_node,
        rviz_node,
    ])
