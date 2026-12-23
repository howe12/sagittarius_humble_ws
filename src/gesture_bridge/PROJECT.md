# OpenClaw 机械臂项目 - Agent + 机械臂动作交互框架

> 让 AI Agent 在与用户交流时驱动机械臂做出相应动作

---

## 项目概述

本项目实现了一个 **Agent 与机械臂动作交互框架**，当 AI Agent (Monica) 与用户对话时，根据用户的情感和意图触发机械臂的相应动作，实现更自然的多模态交互体验。

---

## 系统架构

```
用户 (Feishu/Telegram/...)
        ↓
   Monica (Agent)
        ↓
   情感/意图分析
        ↓
   /agent_gesture/request (ROS 话题)
        ↓
   Gesture Bridge (桥接节点)
        ↓
   情感映射 (YAML 配置)
        ↓
   /robot_gesture/play
        ↓
   Gesture Player (动作播放器)
        ↓
   FollowJointTrajectory Action
        ↓
   ros2_control + SDK → 机械臂
```

---

## 核心组件

### 1. gesture_bridge

**功能**: Agent 与机械臂之间的桥接节点

**位置**: `~/Music/sagittarius_humble_ws/src/gesture_bridge/`

**话题接口**:

| 话题 | 类型 | 方向 | 说明 |
|------|------|------|------|
| `/agent_gesture/request` | `std_msgs/String` | ← | Agent 请求输入 |
| `/robot_gesture/play` | `std_msgs/String` | → | 转发给播放器 |
| `/robot_gesture/status` | `std_msgs/Bool` | → | 机械臂在线状态 |
| `/robot_gesture/stop` | `std_msgs/Empty` | ← | 停止命令 |

**功能特性**:
- 情感/意图 → 动作 映射
- 心跳检测 (检查 Action Server)
- 消息队列 (离线缓冲)
- 降级逻辑 (离线静默失败)

### 2. sagittarius_robot_control

**功能**: 机械臂动作播放器

**位置**: `~/Music/sagittarius_humble_ws/src/Sag_Robot_Control/`

**话题**: `/robot_gesture/play`

**动作库**: `config/gestures.yaml`

---

## 快速开始

### 1. 环境准备

```bash
# 加载工作空间
cd ~/Music/sagittarius_humble_ws
source install/setup.bash

# 检查机械臂连接
ls -la /dev/sagittarius_0
```

### 2. 启动步骤

```bash
# 步骤1: 启动 MoveIt (真机模式)
ros2 launch sagittarius_moveit demo_true.launch.py robot_model:=sgr532 device_type:=actual

# 步骤2: 启动 Gesture Player
ros2 run sagittarius_robot_control gesture_player

# 步骤3: 启动 Bridge (可选)
ros2 run gesture_bridge gesture_bridge_node
```

### 3. 测试动作

```bash
# 直接测试动作
ros2 topic pub /robot_gesture/play std_msgs/msg/String "{data: 'nod'}"
ros2 topic pub /robot_gesture/play std_msgs/msg/String "{data: 'thinking'}"
ros2 topic pub /robot_gesture/play std_msgs/msg/String "{data: 'shake_head'}"
ros2 topic pub /robot_gesture/play std_msgs/msg/String "{data: 'breathing'}"
ros2 topic pub /robot_gesture/play std_msgs/msg/String "{data: 'home'}"

# 通过 Bridge 测试 (关键词触发)
ros2 topic pub /agent_gesture/request std_msgs/msg/String "{data: '太棒了'}"    # → nod
ros2 topic pub /agent_gesture/request std_msgs/msg/String "{data: '怎么办'}"    # → thinking
ros2 topic pub /agent_gesture/request std_msgs/msg/String "{data: '不懂'}"      # → shake_head
```

---

## 动作配置

### 修改现有动作

编辑 `~/Music/sagittarius_humble_ws/src/Sag_Robot_Control/config/gestures.yaml`

```yaml
poses:
  home:
    joints: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    duration: 2.0

gestures:
  nod:
    description: "点头"
    loop: false
    sequence:
      - pose: home
        duration: 0.5
      - pose: nod_down
        duration: 0.5
      - pose: nod_up
        duration: 0.5
      - pose: home
        duration: 0.5
```

### 添加新动作

1. 在 `poses` 中定义基础姿态
2. 在 `gestures` 中定义动作序列

### 修改情感映射

编辑 `~/Music/sagittarius_humble_ws/src/gesture_bridge/config/emotion_gesture_map.yaml`

```yaml
keywords:
  "太棒了|真好|优秀|点赞": nod
  "怎么办|如何|怎么": thinking

intent:
  praise: [nod]
  greet: [nod]
```

### 重要: 重启生效

修改配置后必须重启 gesture_player:
```bash
pkill -f gesture_player
ros2 run sagittarius_robot_control gesture_player
```

---

## 已知问题与解决

### 1. 动作累加

**现象**: 连续执行后关节位置偏移

**解决**: 确保每个动作序列都包含 home 归位

### 2. 配置不生效

**原因**: gesture_player 启动时加载配置，修改后不会自动重新加载

**解决**: 修改配置后必须重启 gesture_player

### 3. 多个 gesture_player 实例

**现象**: 通信不稳定

**解决**: 启动前先清理旧进程
```bash
pkill -f gesture_player
```

---

## Monica 集成 (待实现)

当 Monica 分析用户消息时：

1. 检测用户情感/意图
2. 发送动作请求到 `/agent_gesture/request`
3. Bridge 转发并触发机械臂动作

---

## 开发指南

### 目录结构

```
~/Music/sagittarius_humble_ws/src/
├── gesture_bridge/              # Bridge 节点
│   ├── gesture_bridge/
│   │   └── node.py           # 主节点
│   ├── config/
│   │   └── emotion_gesture_map.yaml
│   └── launch/
│
├── sagittarius_robot_control/ # 动作播放器
│   ├── sagittarius_robot_control/
│   │   └── gesture_player.py
│   ├── config/
│   │   └── gestures.yaml
│   └── launch/
│
└── sagittarius_moveit/        # MoveIt 配置
```

### 相关 ROS 话题/服务

- Action Server: `/sgr532/arm_controller/follow_joint_trajectory`
- Joint States: `/sgr532/joint_states`

---

## 参考命令

```bash
# 检查 Action Server
ros2 action list -t

# 查看话题
ros2 topic list | grep gesture

# 监听话题
ros2 topic echo /robot_gesture/play

# 检查进程
ps aux | grep gesture

# 重启 ROS daemon
ros2 daemon stop && ros2 daemon start
```

---

*更新于 2026-03-11*
