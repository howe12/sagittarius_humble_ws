"""
直接参数测试 MoveIt
"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    # 直接内联 URDF（最小化版本）
    robot_description = '''<?xml version="1.0"?>
<robot name="sgr532">
    <link name="sgr532/base_link">
        <visual><geometry><cylinder radius="0.1" length="0.1"/></geometry></visual>
        <collision><geometry><cylinder radius="0.1" length="0.1"/></geometry></collision>
    </link>
    <joint name="joint1" type="revolute">
        <parent link="sgr532/base_link"/><child link="sgr532/link1"/>
        <origin xyz="0 0 0.1"/><axis xyz="0 0 1"/>
        <limit lower="-3.14" upper="3.14" effort="100" velocity="1"/>
    </joint>
    <link name="sgr532/link1">
        <visual><geometry><cylinder radius="0.05" length="0.2"/></geometry></visual>
        <collision><geometry><cylinder radius="0.05" length="0.2"/></geometry></collision>
    </link>
    <joint name="joint2" type="revolute">
        <parent link="sgr532/link1"/><child link="sgr532/link2"/>
        <origin xyz="0 0 0.2"/><axis xyz="0 1 0"/>
        <limit lower="-1.57" upper="1.57" effort="100" velocity="1"/>
    </joint>
    <link name="sgr532/link2">
        <visual><geometry><cylinder radius="0.04" length="0.3"/></geometry></visual>
        <collision><geometry><cylinder radius="0.04" length="0.3"/></geometry></collision>
    </link>
    <joint name="joint3" type="revolute">
        <parent link="sgr532/link2"/><child link="sgr532/link3"/>
        <origin xyz="0 0 0.3"/><axis xyz="0 1 0"/>
        <limit lower="-2.35" upper="2.35" effort="100" velocity="1"/>
    </joint>
    <link name="sgr532/link3">
        <visual><geometry><cylinder radius="0.04" length="0.2"/></geometry></visual>
        <collision><geometry><cylinder radius="0.04" length="0.2"/></geometry></collision>
    </link>
    <joint name="joint4" type="revolute">
        <parent link="sgr532/link3"/><child link="sgr532/link4"/>
        <origin xyz="0 0 0.2"/><axis xyz="1 0 0"/>
        <limit lower="-3.14" upper="3.14" effort="50" velocity="1"/>
    </joint>
    <link name="sgr532/link4">
        <visual><geometry><cylinder radius="0.03" length="0.1"/></geometry></visual>
        <collision><geometry><cylinder radius="0.03" length="0.1"/></geometry></collision>
    </link>
    <joint name="joint5" type="revolute">
        <parent link="sgr532/link4"/><child link="sgr532/link5"/>
        <origin xyz="0 0 0.1"/><axis xyz="0 1 0"/>
        <limit lower="-2.09" upper="2.09" effort="50" velocity="1"/>
    </joint>
    <link name="sgr532/link5">
        <visual><geometry><cylinder radius="0.03" length="0.1"/></geometry></visual>
        <collision><geometry><cylinder radius="0.03" length="0.1"/></geometry></collision>
    </link>
    <joint name="joint6" type="revolute">
        <parent link="sgr532/link5"/><child link="sgr532/link_grasping_frame"/>
        <origin xyz="0 0 0.1"/><axis xyz="1 0 0"/>
        <limit lower="-3.14" upper="3.14" effort="50" velocity="1"/>
    </joint>
    <link name="sgr532/link_grasping_frame">
        <visual><geometry><sphere radius="0.02"/></geometry></visual>
        <collision><geometry><sphere radius="0.02"/></geometry></collision>
    </link>
</robot>'''

    # 直接内联 SRDF
    robot_description_semantic = '''<?xml version="1.0"?>
<robot name="sgr532">
    <virtual_joint name="world_joint" type="fixed" parent_frame="world" child_link="sgr532/base_link"/>
    <group name="arm">
        <chain base_link="sgr532/base_link" tip_link="sgr532/link_grasping_frame"/>
    </group>
    <group_state name="home" group="arm">
        <joint name="joint1" value="0"/><joint name="joint2" value="0"/>
        <joint name="joint3" value="0"/><joint name="joint4" value="0"/>
        <joint name="joint5" value="0"/><joint name="joint6" value="0"/>
    </group_state>
    <disable_collisions link1="sgr532/base_link" link2="sgr532/link1" reason="Adjacent"/>
    <disable_collisions link1="sgr532/link1" link2="sgr532/link2" reason="Adjacent"/>
    <disable_collisions link1="sgr532/link2" link2="sgr532/link3" reason="Adjacent"/>
    <disable_collisions link1="sgr532/link3" link2="sgr532/link4" reason="Adjacent"/>
    <disable_collisions link1="sgr532/link4" link2="sgr532/link5" reason="Adjacent"/>
    <disable_collisions link1="sgr532/link5" link2="sgr532/link_grasping_frame" reason="Adjacent"/>
</robot>'''

    # Robot State Publisher
    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description}]
    )

    # Move Group - 只传必需参数
    move_group = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        name='move_group',
        output='screen',
        parameters=[
            {'robot_description': robot_description},
            {'robot_description_semantic': robot_description_semantic},
            {'use_sim_time': False},
        ]
    )

    return LaunchDescription([rsp, move_group])
