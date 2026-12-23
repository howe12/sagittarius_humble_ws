#!/bin/bash
# 完整的 MoveIt + Gazebo 启动脚本

echo "=== Sagittarius Arm MoveIt + Gazebo 启动 ==="

# 设置环境
export ROS_DOMAIN_ID=0
source /opt/ros/humble/setup.bash
source ~/sagittarius_humble_ws/install/setup.bash

# 1. 启动 Gazebo
echo "[1/5] 启动 Gazebo..."
ign gazebo -v 4 -r empty.sdf &
sleep 8

# 2. 生成 URDF
echo "[2/5] 生成 URDF..."
xacro ~/sagittarius_humble_ws/src/Sag_Bringup/sagittarius_descriptions/urdf/sgr532.urdf.xacro > /tmp/sgr532.urdf

# 3. 启动 robot_state_publisher
echo "[3/5] 启动 robot_state_publisher..."
ros2 run robot_state_publisher robot_state_publisher /tmp/sgr532.urdf &
sleep 3

# 4. 创建机械臂
echo "[4/5] 创建机械臂模型..."
ros2 run ros_gz_sim create -name sgr532 -topic /robot_description -x 0 -y 0 -z 0

# 5. 启动 MoveIt
echo "[5/5] 启动 MoveIt..."
ros2 launch sagittarius_moveit demo_true.launch.py robot_model:=sgr532

echo "=== 完成 ==="
