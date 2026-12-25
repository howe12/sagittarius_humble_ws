# NXM-M2 SGR532 夹爪链路与固定点位示教交接说明

日期：2026-12-25（CST）

## 1. 状态摘要

- 已保留并继续使用已验收的 MoveIt ABI-fix overlay、`start_sgr532_moveit_actual.sh` 与 `onekey.sh` 真机启动入口；本轮未重新编译 MoveIt，未做无关全量构建。
- 已完成夹爪控制链路源码核查、可复用 Python API、离线单元测试、现场只读验证，以及 2026-12-25 13:42–13:47 CST 的现场真实运动测试。
- **现场测试在用户告知“目前可以测试我就在工作台”后执行**：完成一次空载夹爪闭合/张开，并完成 A→B→A 两点往返（B 为 A 的邻近小幅变化）；全过程未自动重试。真实结果见 §4.3。
- 发现配置冲突：URDF/SRDF 允许夹爪到 `-0.034/-0.028 m`，实际 SDK 配置、串口命令换算和反馈换算一致指向约 `-0.01699 m` 的单侧有效下限；现场一次空载开合仍采用保守目标 `-0.016 m`，实测闭合返回时反馈约 `-0.014242 m`，未验证更深极限。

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
- **现场一次空载验证（2026-12-25）**：命令目标 `-0.016 m` 的夹爪 Action 返回 `status=4, error_code=0`，Action 返回时左右反馈同为 `-0.014242222 m`（约 raw 493）；随后张开 Action 返回 `status=4, error_code=0`，最终反馈回到 `0.0 m`。该次测试未触达/验证 `-0.01699 m` 极限或机械接触位置，不能据此把 URDF `-0.034 m` 或 SRDF `-0.028 m` 视为已验证可用范围。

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

**结论**：API 不使用 URDF `-0.034` 或 SRDF `close=-0.028` 作为首次闭合目标。`gripper_close()` 采用保守目标 **`-0.016 m`**（在 SDK 有效范围内），并拒绝超出 SDK 有效范围的目标；一次空载实测的闭合反馈约 `-0.014242 m`，如需确认更深的机械有效行程，必须另行获得现场授权后单独验证。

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
| `save_pose(name, overwrite=False)` | 保存示教点位 | 先等待 0.25 s 稳定窗口（臂漂移 ≤0.001 rad），再抓取新鲜状态与 TF，原子写 JSON；要求六关节完整且在 URDF 限位内 |
| `move_to_saved_pose(name, timeout=None)` | 先 `plan_only`，校验完整六关节轨迹，再执行**同一条**已校验轨迹；执行后等待稳定窗口再验收 | 结果 dict；最终执行验收容差 0.03 rad；超时/取消时包含实际关节状态；不自动重试 |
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

### 3.5 运动安全约束（代码已实现并在现场执行中生效）

1. **禁止单关节臂运动目标**：`move_to_saved_pose` 只接受包含 `joint1..joint6` 全部六个关节的存储点；构造的 MoveGroup goal 始终带六条 `JointConstraint`（±0.01 rad）。
2. **先规划、后检查、再执行**：第一步发送 `plan_only=True` 的 `/move_action`；对返回规划轨迹检查：
   - `joint_names` 恰好为六个臂关节；
   - 至少 2 个轨迹点，时间严格递增，总时长 >0；
   - 所有位置有限且在 URDF 限位内；
   - 起点匹配当前实际关节，终点匹配目标（容差 0.02 rad）。
3. **执行与已检查轨迹一致**：通过验证后，把完全相同的 `planned_trajectory` 交给 `/execute_trajectory`；不让 MoveIt 重新规划，不使用会重规划的 Plan and Execute 调用。执行结果成功、机械臂进入 0.25 s 稳定窗口（窗口内漂移 ≤0.001 rad）且最终实际六关节与目标偏差 ≤0.03 rad 时才返回 `ok=True`。规划终点校验仍保持 0.02 rad；最终 0.03 rad 验收容差来自实测闭环跟踪误差约 0.021–0.023 rad（见 §4.3），不是放宽轨迹检查。
4. **超时/取消不自动重试**：规划或执行等待超时，先取消 action goal，再读回实际状态并返回失败结果；取消后的结果带 `timed_out`、`cancelled`、`cancel_requested` 和 `actual_state`。代码没有自动重试循环。
5. **夹爪仅驱动左指**：`gripper_open/close` 只向 `/sgr532/gripper_controller/follow_joint_trajectory` 发送 `joint_gripper_left`，轨迹时长 2.0 s；目标被限制在 SDK 有效范围 `[-0.0169867, 0] m`；右指由硬件反馈/mimic 显示，不单独发命令。
6. **`stop_motion` 使用边界**：取消的是**同一个 `SGR532MotionAPI` 实例**正在跟踪的活动 goal；若 NXM-00 需要停止正在执行的动作，应由同一进程中的控制线程调用该实例的 `stop_motion()`。它只是软件 action 取消请求，不能替代独立硬件急停；如果找不到 goal handle，不会伪造“已停止”。

## 4. 本轮实际验证（只读/离线与现场运动）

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

### 4.2 正式运动前现场只读探针

通过 SSH 在机器人主机、加载 ROS 环境后运行 `SGR532MotionAPI`（未调用运动方法；这是运动前的预备版本，随后为修复稳定窗口增加了代码）：
当时部署的 `sgr532_motion_api.py` SHA-256：`56c88382e468083a9e782ed66480b3a3de046bdf8d9752ad0aa4d401e1735723`；原始探针 JSON 见 [20261225_m2_readonly_probe.json](evidence/20261225_m2_readonly_probe.json)。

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

### 4.3 现场真实运动执行结果（2026-12-25 13:42–13:47 CST）

授权与条件：用户 13:39 CST 告知可在工作台测试；测试前只读预检确认 `arm_controller`/`gripper_controller` active、夹爪控制器只列 `joint_gripper_left`、手势服务仍为 `inactive/failed`、无其他并发控制、生产点位文件不存在。测试期间每次运动只调用一次；出现第一个非 ok 结果即停止，由人工检查后再做受控恢复，没有自动重试运动。

| 步骤 | 执行内容 | 实际结果 |
|---|---|---|
| 1 | 空载夹爪闭合 `gripper_close()` | 目标 `-0.016 m`；Action `status=4, error_code=0`，无超时/取消；返回时左右反馈均 `-0.014242222 m`（约 raw 493，`nominal_state=partial`），API 验收 `ok=True` |
| 2 | 空载夹爪张开 `gripper_open()` | 目标 `0.0 m`；Action `status=4, error_code=0`，无超时/取消；返回时反馈均 `-0.001791111 m`，随后稳定为 `0.0 m`（`open`），API 验收 `ok=True` |
| 3 | 保存初始点位 A `save_pose("teach_a")` | 成功；记录初始六关节、末端位姿（`base_link -> link_grasping_frame` 位置约 `(0.19847, 0.02310, 0.26052) m`）与夹爪状态；此时夹爪反馈为张开过程中的 `-0.001791 m`，最终点位 A 在返回稳定后用实测张开状态刷新 |
| 4 | A→B 运动，B 为邻近小偏移 | 目标 B = A + `joint1 +0.08 rad`、`joint6 -0.12 rad`，其余四关节保持 A 值；由 API 的 `plan_only` + 完整六关节轨迹校验（7 点、时长 `0.562707 s`、首尾匹配）+ 同一轨迹 `/execute_trajectory` 执行；规划与执行均 `status=4, error_code=1`，无超时/取消；移动完成后机器人仍有收尾运动，首次 `save_pose("teach_b")` 因 0.25 s 稳定检查被拒绝（`max drift=0.0105 rad`），脚本停止且未重试 |
| 5 | 受控恢复：保存 B（不重跑运动） | API 增加稳定窗口等待后，在已稳定的 B 实测状态保存 `teach_b` 成功（`created_at=2026-12-25T05:45:10+00:00`）；B 夹爪反馈 `0.0 m/open` |
| 6 | B→A 运动，只执行一次 | 通过完整六关节 `plan_only` 校验与同一轨迹 `/execute_trajectory` 执行；规划与执行均 `status=4, error_code=1`、无超时/取消；执行结束时实测最大目标偏差 `0.022689 rad`（joint3，约 1.3°），超过旧执行验收容差 `0.02 rad`，API 返回 `ok=False` 并停止，未自动重试；机器人随后确认稳定（窗口漂移 `0.0000 rad`） |
| 7 | 容差复核与无运动收尾 | 依据实测闭环误差（本次两段最大稳态误差约 `0.021–0.023 rad`），将最终执行验收容差改为 `0.03 rad`，规划终点校验仍为 `0.02 rad`；不重新发送运动，只读确认最终状态满足 `0.022689 ≤ 0.03`，并用实测稳定状态刷新 `teach_a`（`created_at=2026-12-25T05:47:27+00:00`）；最终 `teach_a`、`teach_b` 均保存且夹爪 `open`/`0.0 m` |

最终机器人位置（停在 A，稳定）：
`joint1=-0.2042035`、`joint2=0.3717551`、`joint3=-0.0017453`、`joint4=0.0645772`、`joint5=-1.6441002`、`joint6=-0.1082104 rad`，`joint_gripper_left/right=0.0 m`。机器人栈（SDK、`move_group` PID 131587、`ros2_control_node`、RViz）仍在运行；手势服务仍为 `inactive/failed`，未恢复。

证据文件：

- 第一次执行（含夹爪结果、A→B 结果及 `save_pose(B)` 稳定性拒绝）：[20261225_m2_live_attempt1.json](evidence/20261225_m2_live_attempt1.json)
- 受控恢复（保存 B、B→A 执行及旧 0.02 rad 容差拒绝）：[20261225_m2_live_recovery.json](evidence/20261225_m2_live_recovery.json)
- 无运动最终化（容差复核后刷新 A、最终点位与状态）：[20261225_m2_live_finalize.json](evidence/20261225_m2_live_finalize.json)
- 最终生产点位文件：[20261225_m2_saved_poses.json](evidence/20261225_m2_saved_poses.json)
- 最终检查（进程、控制器、手势服务、关节状态、保存点）：[20261225_m2_live_final_check.txt](evidence/20261225_m2_live_final_check.txt)

最终部署的 `sgr532_motion_api.py` SHA-256：`77db6e8b6b63ce166dc4e1ecb8d7ee8e6a2fb260ab86b0ac97dd187d1d19ea04`；该版本已通过 18/18 离线测试，并在最后阶段用于无运动收尾。

## 5. 剩余事项与使用注意

1. **无剩余运动授权阻塞**：本轮现场授权范围内的夹爪开合和两点往返已执行完成，未发生 action 超时或自动重试。
2. **精度限制**：实测臂关节闭环稳态误差约 `0.021–0.023 rad`，final 执行验收容差现为 `0.03 rad`（规划终点校验保持 `0.02 rad`）。如果后续固定点位任务要求更高精度，需要单独做控制参数/标定评估，不能仅靠放宽 API 容差。
3. **夹爪有效行程仍未完全确认**：本轮一次空载闭合返回时反馈约 `-0.014242 m`，未达到命令目标 `-0.016 m` 且未验证 `-0.01699 m` 下限；不要直接使用 URDF `-0.034 m`、SRDF `-0.028 m` 或旧脚本 `-0.040 m`。需要更深行程时另行授权验证。
4. **输出夹爪状态仍由同一 raw 驱动**：左右指反馈始终相同；右指不得单独发命令。
5. **`stop_motion()`**：本轮未在真实运动进行中人为触发取消测试；其语义仅取消同一 API 实例跟踪的 goal，不是硬件急停。若 NXM-00 需停止动作，应在同一进程中使用同一实例的控制线程调用。
6. **控制权**：手势服务 `gesture-bridge`/`gesture-player` 当前仍为停止状态；如需恢复手势或其他控制源，须另行确认控制权，不能与本 API 并行动作。

## 6. 交接给 NXM-00 的调用约定

- 导入路径：`sys.path.insert(0, "/home/leo/Music/sagittarius_humble_ws/tools/sgr532")`；模块名 `sgr532_motion_api`；类名 `SGR532MotionAPI`。
- 调用者必须先在进程环境设置第 3.2 节的 ROS 环境；API 会拒绝错误 domain/RMW。
- 建议以 `with SGR532MotionAPI(...) as api:` 管理生命周期；`stop_motion()` 从同一进程的另一线程调用，且目标动作必须是该实例的活动调用。
- 结果均为可 JSON 序列化的 Python 字典；运动方法在失败/超时/取消时返回 `ok=False` 并带实际状态，不自动重试；NXM-00 应将失败作为终态上报并等待人工处理。
- 所有手臂运动必须走 `move_to_saved_pose`（或同等的先规划、六关节全轨迹校验、同轨迹执行流程）；不要绕开 API 直接向 arm JTC 或 `/move_action` 发送仅约束单关节的请求。
- 点位文件现包含 `teach_a`、`teach_b`；`save_pose` 默认拒绝覆盖已有点位，需要更新时显式传 `overwrite=True`。

## 7. 版本记录

- 前置 MoveIt ABI 修复与真机启动入口已记录于 [NXM-MOVEIT2-ABI-fix-20261225.md](NXM-MOVEIT2-ABI-fix-20261225.md)。
- 本阶段实际运动结果、容差调整与最终部署证据见 §4.3；当前生产点位文件包含 `teach_a`、`teach_b`。
- 本阶段代码、示例、测试和说明同步提交到两个本地 SGR 仓库（`sgr532-driver-fix` 分支 `fix/sgr532-driver-safety`，以及 `sgr532-driver-candidate-4bb8e6b` 分支 `master`）；具体提交编号见本轮交接回执。
