#!/bin/bash
# Sagittarius Arm Gazebo 启动脚本
# 使用方法: ./start_gazebo.sh

echo "=== Sagittarius Arm Gazebo 启动脚本 ==="

# 1. 清理环境
echo "[1/5] 清理环境..."
pkill -9 ign 2>/dev/null
pkill -9 ros2-daemon 2>/dev/null
sleep 2

# 2. 设置环境
echo "[2/5] 设置环境变量..."
export ROS_DOMAIN_ID=0
source /opt/ros/humble/setup.bash
ros2 daemon start

# 3. 启动 Gazebo
echo "[3/5] 启动 Gazebo (后台)..."
ign gazebo -v 4 -r empty.sdf &
sleep 8

# 4. 启动 robot_state_publisher
echo "[4/5] 启动 robot_state_publisher (后台)..."
ros2 run robot_state_publisher robot_state_publisher /home/leo/sagittarius_arm/config/sgr532_clean.urdf &
sleep 3

# 5. 创建机械臂
echo "[5/5] 创建机械臂模型..."
ros2 run ros_gz_sim create -name sgr532 -topic /robot_description -x 0 -y 0 -z 0

echo "=== 完成! ==="
echo "请在 Gazebo GUI 中查看机械臂"
