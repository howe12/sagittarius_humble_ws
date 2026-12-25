# NXM-M2 SGR532 夹爪链路与固定点位示教交接说明

日期：2026-12-25（CST）

## 1. 状态摘要

- 已保留并继续使用已验收的 MoveIt ABI-fix overlay、`start_sgr532_moveit_actual.sh` 与 `onekey.sh` 真机启动入口；本轮未重新编译 MoveIt，未做无关全量构建。
- 已完成夹爪控制链路源码核查、可复用 Python API、离线单元测试和现场只读验证。
- **未获得本轮真实运动授权，未发送夹爪开合或机械臂运动 goal，也未保存生产示教点或执行两点往返。** 当前只完成代码与只读准备。
- 发现必须优先处理的配置冲突：URDF/SRDF 允许夹爪到 `-0.034/-0.028 m`，而实际 SDK 配置、串口命令换算和反馈换算相互一致地指向约 `-0.01699 m` 的单侧有效下限。首次空载夹爪测试前需现场确认，并采用保守目标 `-0.016 m`。

## 2. 夹爪链路核查结果

### 2.1 硬件模型、控制器与接口

| 项目 | 结论 | 证据状态 |
|---|---|---|
| 夹爪关节 | `joint_gripper_left`、`joint_gripper_right` 均为 `prismatic`，URDF 限位均为 `[-0.034, 0] m`，`0` 为张开，负值为闭合方向 | 已通过源码确认 |
| 左右关系 | `joint_gripper_right` 通过 `<mimic joint="joint_gripper_left" multiplier="1" offset="0"/>` 跟随左指 | 已通过源码确认（`src/Sag_Bringup/sagittarius_descriptions/urdf/sgr532.urdf.xacro:705`） |
| 实际控制器 | `gripper_controller` 为 active 的 `JointTrajectoryController`；运行时 `joints` 仅 `['joint_gripper_left']` | 已实测（本会话只读查询，2026-12-25） |
| 硬件接口 | `joint_gripper_left/position` 为 `[available][claimed]`；`joint_gripper_right/position` 为 `[available][unclaimed]`。状态接口左右均存在 | 已实测（`ros2 control list_hardware_interfaces`） |
| 实际控制映射 | `demo_true.launch.py` 加载 `config/controllers/sgr532_controllers.yaml`；其中 `/sgr532/gripper_controller` 只列 `joint_gripper_left`。`config/moveit_controllers.yaml` 同时列左右，**但不是本次实际加载的配置** | 已通过源码确认 |
| 单独的右指命令 | 禁止向 `joint_gripper_right` 单独发命令；`mimic` 由左指驱动，右指 command interface 为 unclaimed | 已实测 + 源码确认 |
| 夹爪 Action | `/sgr532/gripper_controller/follow_joint_trajectory` 存在；轨迹只应包含 `joint_gripper_left` | 已实测（action list） |

### 2.2 命令换算链路

1. `gripper_controller` 的 `joint_gripper_left/position` 命令进入 `SgrHardwareInterface::write`。
2. 硬件接口在 `/sgr532/commands/joint_single` 发布 `JointSingleCommand`（`cmd = q`）。
3. SDK `sgr_sub_command_single` 校验有限值后调用 `arm_set_gripper_linear_position(msg->cmd * 2.0)`（`src/Sag_Bringup/sdk_sagittarius_arm/src/sdk_sagittarius_arm_real.cpp:325`）。
4. `gripper_degree_from_distance(distance, out_degree)` 计算：
   `degrees = -(3462.0 * (distance / 2.0)) * 10.0`（`src/Sag_Bringup/sdk_sagittarius_arm/include/sdk_sagittarius_arm/sdk_safety_utils.h:81-93`），再转 `short`。
5. 代入 `distance = 2*q`，得到 **raw 命令值（约）= `-34620 * q`**。例如：
   - `q = 0.0 m` → raw `0`（张开）
   - `q = -0.014 m` → raw `484.7`
   - `q = -0.016 m` → raw `553.9`
   - `q = -0.028 m` → raw `969.4`
   - `q = -0.034 m` → raw `1177.1`

### 2.3 反馈来源与有效范围

SDK 串口反馈直接写入左右两个状态关节，**两者来自同一个原始 `int16` 计数，不是两个独立传感器**：

```cpp
// sdk_sagittarius_arm_real.cpp:365-368
joint_state.name[6] = "joint_gripper_left";
joint_state.position[6] = -(short(buf[12]|buf[13]<<8))*0.026/900.0;
joint_state.name[7] = "joint_gripper_right";
joint_state.position[7] = -(short(buf[12]|buf[13]<<8))*0.026/900.0;
```

即反馈换算为 `q_feedback = -raw * 0.026 / 900` m。

SDK 配置 `src/Sag_Bringup/sdk_sagittarius_arm/cfg/sgr532.yaml:46-50` 给出：

```yaml
joint_gripper_left:
  Min_Position_Limit: 588
  Max_Position_Limit: 0
```

把 `raw = 588` 代入反馈式：`q = -588 * 0.026 / 900 = -0.0169867 m`。把同一 q 代入命令式得到 raw `588`，两条独立换算式在 `raw=588` 处一致。因此：

- **已通过源码确认的 SDK 有效原始范围**：`0..588` counts；
- **与 SDK 配置/反馈换算一致的单侧有效行程**：约 `0.01699 m`（约 17 mm），对应关节范围约 `[-0.01699, 0] m`；
- **尚未真机验证**：实际电机行程、机械停止位置、反馈是否始终不变、夹具是否能到达该下限，仍待授权后的空载开合实测。

### 2.4 配置冲突与开口几何

| 来源 | 数值 | 说明 |
|---|---|---|
| URDF 限位 | `[-0.034, 0] m` | `sgr532.urdf.xacro:58-64, 632-633, 699-700` |
| SRDF 命名状态 | `open=0`、`middle=-0.014`、`close=-0.028` m | `sgr532.srdf.xacro:61-72` |
| SDK 配置 raw 限位 | `588..0` | `sgr532.yaml:46-50` |
| SDK 命令/反馈一致有效下限 | 约 `-0.01699 m` | `gripper_degree_from_distance` + 反馈公式 |
| 旧示例夹爪闭合值 | 常见 `-0.028`；部分脚本用 `-0.040` | 旧脚本仅作历史参考；`-0.040` 已超出 URDF 下限 |

几何估算（仅源码/网格，不是实测尺寸）：

- 两指关节原点 y 坐标为 `+0.033 m` / `-0.033 m`，中心距约 `0.066 m`。
- STL 网格 y 范围：左指 `[-0.010, +0.013]`，右指 `[-0.013, +0.010]` m。
- 按网格内侧面推算，`q=0` 时净开口约 `0.066 - 2*0.010 = 0.046 m`（46 mm）；**这是模型包围盒估算，不是实机开口宽度测量**。
- 按该包围盒模型，`q=-0.028` 时两指模型会互相重叠约 10 mm；SRDF 未禁用左右指碰撞。`q≈-0.01699` 时估算净开口约 12 mm。实际机械形状、接触和有效行程必须由授权后的空载观察/实测确认，不能把模型估算当作硬件事实。

**结论**：在未完成现场夹爪开合实测前，API 不使用 URDF `-0.034` 或 SRDF `close=-0.028` 作为首次闭合目标。`gripper_close()` 采用保守目标 **`-0.016 m`**（在 SDK 有效范围内），并拒绝超出 SDK 有效范围的目标。

## 3. 已实现可调用接口

### 3.1 代码位置

- 仓库文件：`tools/sgr532/sgr532_motion_api.py`
- 仓库短示例：`tools/sgr532/sgr532_motion_api_example.py`
- 离线测试：`tools/sgr532/test_sgr532_motion_api.py`
- 现场部署：`/home/leo/Music/sagittarius_humble_ws/tools/sgr532/`（与仓库同名文件）
- 默认示教 JSON：`/home/leo/Music/sagittarius_humble_ws/config/sgr532_saved_poses.json`（可用环境变量 `SGR532_POSE_FILE` 或构造参数 `pose_file=` 覆盖）
- 无需 colcon 编译；在 ROS 2 Humble 运行环境中通过 `sys.path.insert` 导入即可，供 NXM-00 进程/线程调用。

### 3.2 环境与最短示例

调用前已设置环境变量（在 Python 启动前导出）：

```bash
source /opt/ros/humble/setup.bash
source /home/leo/Music/sagittarius_humble_ws/install/setup.bash
export ROS_DOMAIN_ID=12
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_LOCALHOST_ONLY=0
```

```python
import sys
sys.path.insert(0, "/home/leo/Music/sagittarius_humble_ws/tools/sgr532")
from sgr532_motion_api import SGR532MotionAPI

with SGR532MotionAPI() as api:
    print(api.get_robot_state())
    # 以下调用会保存/发送运动；须现场确认并授权后再启用：
    # api.save_pose("teach_a")
    # api.move_to_saved_pose("teach_a")
    # api.gripper_close()
    # api.gripper_open()
    # api.stop_motion()
```

环境不匹配（不是 domain 12、CycloneDDS 或 `ROS_LOCALHOST_ONLY=1`）时构造函数直接拒绝，避免连到错误 ROS 图。

### 3.3 接口清单

| 方法 | 作用 | 返回要点 |
|---|---|---|
| `get_robot_state()` | 读取新鲜 `/sgr532/joint_states` 与 TF | 型号、时间、参考系、八个关节位置、夹爪状态、末端位姿 |
| `get_joint_positions()` | 读取八个关节当前位置 | `{joint1..joint6, joint_gripper_left, joint_gripper_right}`，单位 rad/m |
| `get_end_effector_pose()` | 查询 `sgr532/base_link -> sgr532/link_grasping_frame` TF | 位置、四元数 xyzw、RPY rad、参考系与子帧 |
| `save_pose(name, overwrite=False)` | 保存示教点位 | 原子写 JSON；要求六关节完整且在 URDF 限位内、TF 可用、0.25 s 内关节漂移 ≤0.002 rad |
| `move_to_saved_pose(name, timeout=None)` | 先 `plan_only`，校验完整六关节轨迹，再执行**同一条**已校验轨迹 | 结果 dict；超时/取消时包含实际关节状态；不自动重试 |
| `gripper_open(timeout=None)` | 经夹爪 JTC 低速张开至 `0.0 m` | 结果、实际左右反馈、超时/取消标记；只命令左指 |
| `gripper_close(timeout=None)` | 经夹爪 JTC 低速闭合至保守目标 `-0.016 m` | 同上；当前不使用 `-0.028 m` |
| `stop_motion()` | 取消本 API 实例正在跟踪的 action goal，并读取实际状态 | 是否请求取消、active action、实际关节；软件取消，不等于硬件急停 |

### 3.4 保存点位字段

每个点位至少包含：

```json
{
  "name": "teach_a",
  "robot_model": "sgr532",
  "reference_frame": "sgr532/base_link",
  "created_at": "2026-12-25T04:42:21+00:00",
  "joint_names": ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"],
  "joint_positions_rad": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
  "joint_positions": {"joint1": 0.0, "joint2": 0.0, "joint3": 0.0, "joint4": 0.0, "joint5": 0.0, "joint6": 0.0},
  "end_effector_pose": {
    "reference_frame": "sgr532/base_link",
    "child_frame": "sgr532/link_grasping_frame",
    "position_m": {"x": 0.0, "y": 0.0, "z": 0.0},
    "orientation_xyzw": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
    "rpy_rad": [0.0, 0.0, 0.0]
  },
  "gripper": {
    "joint_names": ["joint_gripper_left", "joint_gripper_right"],
    "positions_m": {"joint_gripper_left": 0.0, "joint_gripper_right": 0.0},
    "nominal_state": "open"
  }
}
```

（示例数值仅说明结构，实际保存时取当时的实时状态。）

### 3.5 运动安全约束（代码已实现，未获授权不执行）

1. **禁止单关节臂运动目标**：`move_to_saved_pose` 只接受包含 `joint1..joint6` 全部六个关节的存储点；构造的 MoveGroup goal 始终带六条 `JointConstraint`（±0.01 rad）。
2. **先规划、后检查、再执行**：第一步发送 `plan_only=True` 的 `/move_action`；对返回规划轨迹检查：
   - `joint_names` 恰好为六个臂关节；
   - 至少 2 个轨迹点，时间严格递增，总时长 >0；
   - 所有位置有限且在 URDF 限位内；
   - 起点匹配当前实际关节，终点匹配目标（容差 0.02 rad）。
3. **执行与已检查轨迹一致**：通过验证后，把完全相同的 `planned_trajectory` 交给 `/execute_trajectory`；不让 MoveIt 重新规划，不使用会重规划的 Plan and Execute 调用。执行结果成功且最终实际六关节在目标 0.02 rad 内才返回 `ok=True`。
4. **超时/取消不自动重试**：规划或执行等待超时，先取消 action goal，再读回实际状态并返回失败结果；取消后的结果带 `timed_out`、`cancelled`、`cancel_requested` 和 `actual_state`。代码没有自动重试循环。
5. **夹爪仅驱动左指**：`gripper_open/close` 只向 `/sgr532/gripper_controller/follow_joint_trajectory` 发送 `joint_gripper_left`，轨迹时长 2.0 s；目标被限制在 SDK 有效范围 `[-0.0169867, 0] m`；右指由硬件反馈/mimic 显示，不单独发命令。
6. **`stop_motion` 使用边界**：取消的是**同一个 `SGR532MotionAPI` 实例**正在跟踪的活动 goal；若 NXM-00 需要停止正在执行的动作，应由同一进程中的控制线程调用该实例的 `stop_motion()`。它只是软件 action 取消请求，不能替代独立硬件急停；如果找不到 goal handle，不会伪造“已停止”。

## 4. 本轮实际验证（只读/离线）

### 4.1 离线单元测试

命令（在机器人主机、系统 Python 3）：

```bash
source /opt/ros/humble/setup.bash
source /home/leo/Music/sagittarius_humble_ws/install/setup.bash
cd /home/leo/Music/sagittarius_humble_ws/tools/sgr532
PYTHONPATH=".:$PYTHONPATH" /usr/bin/python3 -m unittest -v test_sgr532_motion_api.py
```

结果：**18/18 通过**。覆盖：

- 完整六关节轨迹通过、按关节名重排、单关节轨迹拒绝、缺关节拒绝、越限拒绝、NaN 拒绝、起点/终点不匹配拒绝、时间不递增拒绝、单点轨迹拒绝、位置长度错误拒绝；MoveGroup goal 始终生成六条臂关节约束且 `plan_only=True`；
- 臂关节限位、点位名称校验；
- SDK 反馈/命令换算换算一致、保守闭合目标与越界拒绝、夹爪名义状态；
- 单位四元数 RPY 转换。

### 4.2 现场只读探针

通过 SSH 在机器人主机、加载 ROS 环境后运行 `SGR532MotionAPI`（未调用运动方法）：
现场部署的 `sgr532_motion_api.py` SHA-256：`56c88382e468083a9e782ed66480b3a3de046bdf8d9752ad0aa4d401e1735723`；原始探针 JSON 见 [20261225_m2_readonly_probe.json](evidence/20261225_m2_readonly_probe.json)。

| 项目 | 结果 |
|---|---|
| 八个接口 | 全部存在且 callable |
| 当前八关节位置 | `joint1=-0.1989675`、`joint2=0.3926991`、`joint3=0.0209440`、`joint4=0.0698132`、`joint5=-1.6493361`、`joint6=-0.1134464` rad；左右夹爪均 `0.0` m |
| 夹爪状态 | `nominal_state=open`，有效范围返回 `[-0.0169867, 0.0] m`，URDF 范围 `[-0.034, 0.0] m`，模型净开口估算 `0.046 m` |
| 末端位姿 | `sgr532/base_link -> sgr532/link_grasping_frame`；位置 `(0.19847, 0.02310, 0.26052) m`；四元数 xyzw `(-0.02909, 0.57626, 0.01847, 0.81654)`；RPY `(-0.07829, 1.228996, -0.01002) rad` |
| `stop_motion()`（空闲） | `ok=True`，`active_action=null`，`cancel_requested=False`，`still_active=False`，返回实际状态 |
| 临时位姿保存 | 使用 `/tmp/nxm_m2_readonly_probe_poses.json` 保存 `readonly_probe`，字段含名称、六关节位置、末端位姿、参考系、夹爪状态、型号、创建时间；文件写入成功 |
| 运动状态 | **没有发送夹爪 goal，也没有发送任何 `/move_action` 或 `/execute_trajectory` goal**；无生产示教点位写入 |
| 栈状态 | 探针前后 SDK、`move_group`、`ros2_control_node`、RViz 进程仍在；手势服务仍为 `inactive/failed`，未恢复 |

## 5. 当前阻塞与现场授权清单

当前**不能**在未授权情况下执行真实夹爪开合和两点往返。需现场操作者逐项确认并明确授权：

1. **控制权与人员**：确认无其他并发控制/手势动作；手势服务保持停止；现场人员、夹爪周围净空；独立硬件急停在手且有效。
2. **夹爪范围决策**：确认是否接受首次空载闭合目标为保守 `-0.016 m`（而不是 SRDF `-0.028 m`）；授权后先观察实际反馈/raw 对应的范围，必要时单独评审再决定是否调整 URDF/SRDF。不得直接按旧脚本 `-0.040 m` 或 SRDF `close=-0.028` 驱动。
3. **夹爪动作授权**：明确授权一轮“空载闭合到 `-0.016 m` → 张开回 `0.0 m`”；出现超时/错误/异常立即 `stop_motion()` 并报告，不自动重试。
4. **两个固定示教点**：由现场操作者指定/确认两个点位（名称、到达顺序、点位所需姿态，以及是直接用现有安全姿态还是现场示教）；授权保存并在两点间往返一次，并确认完成后保持哪个点位、夹爪状态。
5. **动作前再确认**：现场确认当前姿态与空间安全，确认急停，再允许 API 发送 `/move_action` `/execute_trajectory`；不得与视觉抓取或大模型直控混用。

（在授权前，上述“夹爪结果”和“示教结果”均为待执行，不是已完成真机运动。）

## 6. 交接给 NXM-00 的调用约定

- 导入路径：`sys.path.insert(0, "/home/leo/Music/sagittarius_humble_ws/tools/sgr532")`；模块名 `sgr532_motion_api`；类名 `SGR532MotionAPI`。
- 调用者必须先在进程环境设置第 3.2 节的 ROS 环境；API 会拒绝错误 domain/RMW。
- 建议以 `with SGR532MotionAPI(...) as api:` 管理生命周期；`stop_motion()` 从同一进程的另一线程调用，且目标动作必须是该实例的活动调用。
- 结果均为可 JSON 序列化的 Python 字典；运动方法在失败/超时/取消时返回 `ok=False` 并带实际状态，不自动重试；NXM-00 应将失败作为终态上报并等待人工处理。
- 所有手臂运动必须走 `move_to_saved_pose`（或同等的先规划、六关节全轨迹校验、同轨迹执行流程）；不要绕开 API 直接向 arm JTC 或 `/move_action` 发送仅约束单关节的请求。

## 7. 版本记录

- 前置 MoveIt ABI 修复与真机启动入口已记录于 [NXM-MOVEIT2-ABI-fix-20261225.md](NXM-MOVEIT2-ABI-fix-20261225.md)。
- 本阶段代码、示例、测试和说明同步提交到两个本地 SGR 仓库（`sgr532-driver-fix` 分支 `fix/sgr532-driver-safety`，以及 `sgr532-driver-candidate-4bb8e6b` 分支 `master`）；具体提交编号见本轮交接回执。
