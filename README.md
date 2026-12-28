# Sagittarius Humble ROS2 机械臂项目

基于 ROS2 Humble 的 Sagittarius 机械臂控制项目，支持仿真和真实机械臂控制。

## 环境要求

- Ubuntu 22.04
- ROS2 Humble
- Python 3.10+

## 项目结构

```
sagittarius_humble_ws/
├── src/
│   ├── Sag_Bringup/           # 机械臂启动/驱动包
│   │   ├── sdk_sagittarius_arm/   # 机械臂SDK
│   │   ├── sagittarius_descriptions/  # 机器人模型
│   │   └── ...
│   │
│   ├── Sag_Moveit/            # MoveIt运动规划配置
│   │   ├── sagittarius_humble_moveit/
│   │   └── sagittarius_moveit/
│   │
│   └── Sag_Vision/            # 视觉相关（Apriltag、YOLO、相机）
│
└── onekey.sh                 # 一键启动脚本
```

## 编译

```bash
cd sagittarius_humble_ws
source /opt/ros/humble/setup.bash
colcon build
```

## onekey.sh 功能说明

运行 `./onekey.sh` 可选择以下功能：

### 1. 启动机械臂仿真/真实控制
- **1** - 启动 RViz 仿真（虚拟机械臂）
- **2** - 启动 RViz 真实机械臂控制

### 2. 软链接设置
- **1** - 软连接机械臂设备（/dev/sagittarius）
- **2** - 软连接 USB 相机
- **3** - USB 相机标定
- **4** - 生成 Apriltag 码
- **5** - 眼在手上标定（Eye-in-Hand）
- **6** - 眼在手外标定（Eye-to-Hand）

### 3. 机械臂控制
- 启动 MoveIt 规划
- 关节位置控制
- 夹爪控制

### 4. 视觉功能
- Apriltag 检测
- YOLOv8 目标检测
- 相机标定

## 快速开始

### 1. 编译项目
```bash
cd sagittarius_humble_ws
source /opt/ros/humble/setup.bash
colcon build
```

### 2. 运行仿真
```bash
# 方式一：使用 onekey.sh
./onekey.sh
# 选择 "1" 启动仿真

# 方式二：手动启动
source install/setup.bash
ros2 launch sagittarius_humble_moveit demo.launch.py
```

### 3. 运行真实机械臂
```bash
# 确保机械臂已连接
ls -la /dev/sagittarius*

# 只读预检（不启动驱动/机械臂）
bash start_sgr532_moveit_actual.sh --check

# 启动修复后的 MoveIt + RViz（已含 overlay 和候选驱动校验）
./onekey.sh
# 选择 MoveIt -> 实体机械臂；或直接运行
bash start_sgr532_moveit_actual.sh
```

`start_sgr532_moveit_actual.sh` 固定使用 `ROS_DOMAIN_ID=12`、`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`，按顺序加载 `install` 与 `install-nxm-abi-fix` overlay，并校验候选驱动 `a6c55b7` 哈希、重建的 RViz 插件和 `/dev/sagittarius_0`。手势服务仍活动时默认拒绝启动真机 MoveIt；需先完成现场控制权隔离与硬件急停/人员确认。

2026-12-25 真机验证结果：同一 `move_group` 进程连续 3 次小范围 Plan and Execute 成功（`status=4`、`error_code=1`、关节到位、无崩溃），RViz 插件正常加载；详见 [MoveIt ABI 修复与真机验证记录](docs/NXM-MOVEIT2-ABI-fix-20261225.md) §11。

### SGR532 夹爪与固定点位示教 API（NXM-M2）

可复用 Python 接口位于 `tools/sgr532/sgr532_motion_api.py`，现场部署于 `/home/leo/Music/sagittarius_humble_ws/tools/sgr532/`，提供：

`get_robot_state`、`get_joint_positions`、`get_end_effector_pose`、`save_pose`、`move_to_saved_pose`、`gripper_open`、`gripper_close`、`stop_motion`。

手臂运动接口先执行六关节全约束的 `plan_only`，校验完整六关节规划轨迹后，通过 `/execute_trajectory` 执行同一条已检查轨迹；执行后等待稳定窗口并要求最终六关节偏差在 `0.03 rad` 内（规划终点校验为 `0.02 rad`），超时/取消会读回实际状态且不自动重试。夹爪接口仅命令 `joint_gripper_left`，首次空载闭合采用保守目标 `-0.016 m`（SDK raw 上限 588 对应的有效范围约 `[-0.01699, 0] m`，与 SRDF `close=-0.028` 存在冲突，未验证更深范围）。

**2026-12-25 13:42–13:47 CST 现场授权测试已完成**：一次空载夹爪闭合/张开，以及 `teach_a`/`teach_b` 两点 A→B→A 往返；实际结果（包括夹爪反馈约 `-0.014242 m`、B→A 最大稳态偏差 `0.022689 rad`、未自动重试、最终点位与证据）见 [夹爪与固定点位示教交接说明](docs/NXM-M2-sgr532-gripper-teaching-20261225.md) §4.3。

## 机械臂型号

- **SGR532** - 6轴协作机械臂

## 关节名称
- joint1 ~ joint6（6个关节）
- joint_gripper_left（夹爪）

## 注意事项

1. 首次使用需确保机械臂 USB 设备已正确连接
2. 运行前需要 `source install/setup.bash`
3. 真实机械臂需要设置 `/dev/sagittarius` 软链接

## 机械臂串口自动绑定（udev）

`tools/sgr532/99-nxmind-sgr532.rules` 按现场 USB CDC 设备特征（`idVendor=2e88`、`idProduct=4603`、序列号 `00000000050C`）在开机或热插拔时创建 `/dev/sagittarius_0`，不会按通用 `ttyACM*` 误绑定其他串口设备。更换适配器或机器人后必须更新匹配字段。

在机器人主机安装并立即触发（需要现场 sudo 权限）：

```bash
sudo install -o root -g root -m 0644 tools/sgr532/99-nxmind-sgr532.rules \
  /etc/udev/rules.d/99-nxmind-sgr532.rules
sudo udevadm control --reload-rules
sudo udevadm trigger --action=add /sys/class/tty/ttyACM0
ls -l /dev/sagittarius_0
bash start_sgr532_moveit_actual.sh --check
```

该规则已在 2026-12-28 安装到现场机器人主机；只负责设备节点，不启动驱动。

## 相关文档

- 机械臂SDK: `src/Sag_Bringup/sdk_sagittarius_arm/`
- MoveIt配置: `src/Sag_Moveit/sagittarius_humble_moveit/`
- URDF模型: `src/Sag_Bringup/sagittarius_descriptions/urdf/`
- MoveIt 2.7.4 ABI 修复与真机启动集成说明: [docs/NXM-MOVEIT2-ABI-fix-20261225.md](docs/NXM-MOVEIT2-ABI-fix-20261225.md)
- 夹爪与固定点位示教 API/交接说明: [docs/NXM-M2-sgr532-gripper-teaching-20261225.md](docs/NXM-M2-sgr532-gripper-teaching-20261225.md)

## 联系支持

- 技术支持: howe12@126.com

---
*更新于 2026-03-10*
