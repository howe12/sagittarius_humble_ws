# NXM-02-Sagittarius / MoveIt 2.7.4 ABI 头文件混用修复与真机启动集成说明

> 日期：2026-12-25（Asia/Shanghai）
> 现场主机：`192.168.0.16`，工作区 `/home/leo/Music/sagittarius_humble_ws`
> 状态：**根因已确认；隔离 overlay 修复与 fake hardware 验收通过；真机启动入口已接入 overlay；2026-12-25 真机已完成同进程连续 3 次 Plan and Execute，RViz 插件正常运行。**
> 真机运动由授权操作者确认后执行；本轮未执行抓取、自动回零或大模型直接运动控制。

## 1. 结论摘要

1. 现场 MoveIt 首次执行成功后崩溃 / 第二次无法规划，根因是**编译期头文件 ABI 混用**：工作区 MoveIt 2.7.4 的部分目标在编译时解析到了 `/opt/ros/humble/include/moveit` 的 MoveIt 2.5.9 头文件。
2. 两个版本的 `robot_trajectory::RobotTrajectory` 类布局不同：2.5.9 含 `rclcpp::Clock clock_ros_`，2.7.4 不含。同一进程内混用两套布局，在首条轨迹执行完成后的析构/释放路径造成堆破坏，表现为 `free(): invalid pointer`、`move_group` abort 或 action 结果不返回。
3. 在独立 overlay 中重建了本启动链所需的 MoveIt 包，新构建的 `.o.d` 对 `/opt/ros/humble/include/moveit/` 的依赖均为 0；旧 `install` 未被覆盖。
4. 修复后的库最初只在隔离测试中生效，真机仍通过旧 `onekey.sh` 启动，没有加载 `install-nxm-abi-fix`，所以真机首条轨迹后再次崩溃。将 overlay 加载接入 `onekey.sh` 的 MoveIt 启动分支后，真机恢复正常。
5. 现场另一次 `joint2` 规划失败是**起始关节超限**问题，与 ABI 崩溃相互独立，详见第 7 节。

## 2. 故障现象

- 真机运行 `demo_true.launch.py robot_model:=sgr532 device_type:=actual` 时，第一条轨迹规划/执行可以成功（`Completed trajectory execution with status SUCCEEDED ...`），之后 `move_group` 出现 `free(): invalid pointer`，进程以 `SIGABRT` 退出；或 RViz 只收到 goal accepted，收不到 action 结果，第二次规划失败。
- 隔离 fake hardware（`ROS_DOMAIN_ID=88`、`ROS_LOCALHOST_ONLY=1`）中同样稳定复现，且不启动 SDK、不打开串口、不驱动真实机械臂，因此排除了驱动、串口、控制器、DDS 和真实硬件因素。
- 典型堆栈：
  `ExecutableMotionPlan::~ExecutableMotionPlan()` → `_Sp_counted_ptr_inplace<robot_trajectory::RobotTrajectory>::_M_dispose()` → `free(): invalid pointer`。

## 3. 根因与证据

### 3.1 头文件版本混用

- 工作区源码与已安装库版本为 MoveIt **2.7.4**；关键源码文件（`robot_trajectory.h`、`robot_state.h`、`trajectory_monitor.h`、`plan_representation.h`、`move_action_capability.cpp`）的 SHA-256 与上游 `moveit/moveit2` 标签 `2.7.4` 一致。
- `/opt/ros/humble/share/moveit_core/package.xml` 为 **2.5.9**，其 `/opt/ros/humble/include/moveit/robot_trajectory/robot_trajectory.h:385` 存在 `rclcpp::Clock clock_ros_;`，而工作区 2.7.4 同名文件无此成员。
- 编译命令中 `/opt/ros/humble/include` 的 `-isystem` 排在部分工作区 MoveIt 头文件路径之前，导致同一构建中出现两套头文件。

### 3.2 `.o.d` 直接证据

- `moveit_ros_planning`：16 个 `.o.d` 实际依赖 `/opt/ros/humble/include/moveit/` 下的头文件，包括 `trajectory_monitor.cpp`（`robot_trajectory.h`、`robot_state.h` 等 18 个头文件）、`plan_execution.cpp`、`planning_scene_monitor` 相关目标等。
- `moveit_ros_planning_interface`：`common_objects.cpp.o.d` 同样解析到 `/opt` MoveIt 头文件。
- `moveit_ros_visualization`：18 个运行时插件源文件依赖 `/opt` MoveIt 头文件；`moveit_ros_perception`：`lazy_free_space_updater.cpp.o.d` 依赖 `/opt` 头文件。
- `moveit_core` 与 `moveit_ros_move_group` 的目标未发现 `/opt` MoveIt 头文件依赖；`ldd` 显示库都来自工作区并不能证明编译期 ABI 一致。

### 3.3 崩溃机理

`RobotTrajectory` 在 2.5.9 与 2.7.4 中对象大小和成员偏移不同。链接器按符号名解析，不会检查类布局；一个翻译单元按 2.5.9 布局构造/持有对象，另一个按 2.7.4 布局析构/释放时，会读写错误地址并破坏堆元数据。堆破坏在首条轨迹执行完成后的清理与会话收尾阶段触发或暴露，因此表现为“首条成功、随后崩溃/卡死/第二次失败”，且崩溃时机和现象会随线程与内存分配变化。

## 4. 修复构建（隔离 overlay）

未覆盖旧 `install`，未执行全工作区构建；在以下隔离目录构建：

```text
/home/leo/Music/sagittarius_humble_ws/build-nxm-abi-fix
/home/leo/Music/sagittarius_humble_ws/install-nxm-abi-fix
/home/leo/Music/sagittarius_humble_ws/log-nxm-abi-fix
```

构建参数：

- `-DCMAKE_BUILD_TYPE=RelWithDebInfo`
- `-DCMAKE_EXPORT_COMPILE_COMMANDS=ON`
- 通过 `-DCMAKE_CXX_FLAGS` 将工作区及 overlay 的 MoveIt 头文件目录显式置于 `/opt` 的 `-isystem` 之前
- 使用 `--allow-overriding` 显式允许覆盖 underlay 中的同名包

重建包及构建后 `.o.d` 核查：

| 包 | 说明 | 新 `.o.d` 中 `/opt` MoveIt 依赖 / 总 `.o.d` |
|---|---|---|
| `moveit_ros_planning` | 核心规划执行库 | 0 / 41 |
| `moveit_ros_planning_interface` | MoveGroup 接口库 | 0 / 3 |
| `moveit_ros_perception` | 运行链相关库 | 0 / 12 |
| `moveit_ros_visualization` | RViz 运行时插件 | 0 / 37 |

构建结果：四个包均构建成功；`ros2 pkg prefix` 指向 `install-nxm-abi-fix`，`ldd` 显示 `libmoveit_plan_execution.so.2.7.4`、`libmoveit_planning_scene_monitor.so.2.7.4`、`libmoveit_move_group_interface.so.2.7.4` 等解析到 overlay 或工作区库，不再使用 `/opt` 2.5.9 代码。

## 5. 隔离验收结果

全部测试使用 fake hardware，不启动真实驱动/SDK/串口；正式验收为同一 `move_group` 进程内连续 5 次不同目标 Plan and Execute，检查 action result 返回、`error_code.val == 1`、轨迹非空、joint6 到位、`move_group` 存活且无崩溃。

| 测试 | 结果 |
|---|---|
| Plan Only 连续 2 次（`plan_only=true`） | 通过：`status=4`、`error_code=1`，轨迹 40 / 25 点，进程存活 |
| 分离式 Plan + 独立 `/execute_trajectory` 连续 3 次 | 通过：轨迹 35 / 43 / 40 点，执行 `error_code=1`，关节到位，进程存活 |
| 核心 overlay 下同进程连续 5 次 Plan and Execute（2026-12-24） | 通过：5 次 `error_code=1`，轨迹 18 / 28 / 35 / 34 / 32 点，无崩溃 |
| 最终 overlay（含 visualization/perception）下同进程连续 5 次 Plan and Execute（2026-12-25） | 通过：5 次 `error_code=1`，轨迹 16 / 34 / 39 / 32 / 47 点，关节到位，action result 返回，进程存活；日志 5 次出现 `Solution was found and executed.`，无崩溃 |

## 6. 真机启动集成（`onekey.sh`）

### 6.1 修复后真机仍复现的原因

2026-12-25 真机崩溃栈中的库路径为：

```text
/home/leo/Music/sagittarius_humble_ws/install/moveit_ros_planning/lib/libmoveit_plan_execution.so.2.7.4
```

这是旧 `install` 中的混编库，不是 `install-nxm-abi-fix`。检查当时运行中的 `ros2 launch` 进程环境变量确认 `AMENT_PREFIX_PATH`、`LD_LIBRARY_PATH`、`COLCON_PREFIX_PATH` 均不含 `install-nxm-abi-fix`。根因是 `onekey.sh` 的 MoveIt 启动分支只执行：

```bash
source ${PROJECTPATH}/install/setup.bash
```

没有加载修复 overlay；overlay 修复库虽然存在，但真实启动没有使用它。

### 6.2 现场修复与仓库同步

固化后的真机启动入口为 `start_sgr532_moveit_actual.sh`；`onekey.sh` 的 `start_sagittarius_MoveIt_actual()` 调用该脚本。脚本固定执行：

- 设置 `ROS_DOMAIN_ID=12`、`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`、`ROS_LOCALHOST_ONLY=0`
- 按顺序 `source /opt/ros/humble/setup.bash`、`install/setup.bash`、`install-nxm-abi-fix/setup.bash`
- 校验四个 MoveIt overlay 包路径、重建的 RViz 插件、候选驱动 a6c55b7 的 8 个安装文件哈希、`/dev/sagittarius_0`
- 检查无既有 MoveIt/SDK/`ros2_control_node` 进程；发现 gesture-bridge/gesture-player 活动时默认拒绝启动真机 MoveIt
- `--check` 仅做上述只读预检后退出；预检全部通过后才启动 `demo_true.launch.py robot_model:=sgr532 device_type:=actual use_moveit_rviz:=true`

现场备份：`/home/leo/onekey.sh.nxm-bak-20261225`；使用脚本后的 `onekey.sh` 备份：`/home/leo/onekey.sh.nxm-bak-20261225-v2`。按相同 source 顺序验证：`ros2 pkg prefix moveit_ros_planning` 返回 `install-nxm-abi-fix/moveit_ros_planning`，`move_group` 的 `libmoveit_plan_execution.so` 与 `libmoveit_planning_scene_monitor.so` 解析到 overlay。现场重启 MoveIt 会话后，用户确认连续规划执行恢复正常。

### 6.3 使用约束

- 真机 MoveIt 启动必须使用 `start_sgr532_moveit_actual.sh`（或经 `onekey.sh` 选择 MoveIt → 实体机械臂）；只读预检使用 `bash start_sgr532_moveit_actual.sh --check`。
- 不要只 `source install/setup.bash` 后直接启动 MoveIt，否则会重新加载旧混编库。
- 旧 `install` 仍保留混编库（未覆盖现场可工作的驱动安装）；`install-nxm-abi-fix` 是修复运行链，不要删除。
- 当前仅重建了 SGR532 MoveIt 启动链所需四个包；`moveit_servo`、`pilz_industrial_motion_planner`、`moveit_hybrid_planning` 等未在本启动链使用的包未重建；若后续启用，需要按同样方法补建 overlay。

## 7. 独立问题：起始关节越界

另一次规划失败日志：

```text
Joint 'joint2' from the starting state is outside bounds by a significant margin:
[1.51146 ] should be in the range [-1.57 ], [1.4 ] ...
```

- 当前 `joint2 = 1.51146 rad`，URDF 上限 `1.4 rad`，超出 `0.11146 rad`；`start_state_max_bounds_error = 0.1 rad`（配置位于 `sagittarius_moveit/launch/demo_true.launch.py`，运行日志确认 `0.100000`）。
- 超出量大于容差，`FixStartStateBounds` 不修正该关节，OMPL 报 `Skipping invalid start state (invalid bounds)` 和 `Motion planning start tree could not be initialized!`，最终规划 `FAILURE`。
- 该问题不会产生 `free(): invalid pointer`，与 ABI 崩溃无关。真机应先将关节移回合法范围（或在核对机械实际范围后修正 URDF 限位），不要仅调大 `start_state_max_bounds_error` 绕过。

## 8. 现场资源与操作注意事项

- 2026-12-24 在 NUC 上补建 `moveit_ros_visualization` 时，曾因 `colcon` 默认 `-j8 -l8` 并发编译重型 Qt/RViz 文件耗尽 7.4 GiB 内存和 swap，导致主机失联，后由用户重启恢复；详见 NXMind 文档 `docs/pre-start/NXM-T09-PRE-nuc-build-incident-20261224.md`。
- 后续在机器人主机上编译必须使用资源限制：`MAKEFLAGS='-j1 -l1'`、`--parallel-workers 1`、`nice`/`ionice`，并监控可用内存与 swap；机器人服务运行期间避免编译。2026-12-25 以该约束重建 `moveit_ros_visualization` 用时 6 分 31 秒，构建成功，守卫未触发。
- 本轮未启动真实驱动或向真实机械臂发送运动命令；真机验证的安全条件（急停、人工接管、T12 门禁）仍由现场控制。

## 9. 相关文件

- 现场修复 overlay：`/home/leo/Music/sagittarius_humble_ws/install-nxm-abi-fix/`
- 现场启动脚本：`/home/leo/Music/sagittarius_humble_ws/onekey.sh`
- 现场启动脚本备份：`/home/leo/onekey.sh.nxm-bak-20261225`
- 历史驱动修复报告：[NXM-M2-A-R1 SGR532 离线驱动修复与真机准入准备](NXM-M2-A-R1-sgr532-offline-fix-report.md)

## 10. 真机连续运动验证准备记录（2026-12-25 11:40 CST）

> 以下为验证前状态；11:43 后按授权停止手势服务并完成真机验证，最终结果见第 11 节。

### 10.1 已完成检查（现场只读 + 启动入口 `--check`）

- 已部署驱动/手势 8 个文件 SHA-256 全部与候选 `a6c55b7` 清单一致（`sgr_ros_control`、SDK 节点、gesture_bridge node/policy、gesture_player、control.urdf.xacro、安全头文件）。
- 启动脚本 `--check` 通过项：四个 MoveIt overlay 包路径、重建的 RViz 插件文件、上述 8 个哈希、`/dev/sagittarius_0 -> /dev/ttyACM0` 可读写、无既有 MoveIt/SDK/`ros2_control_node` 进程。
- 现场进程：无 SDK/驱动/控制器/MoveIt；`gesture-bridge.service`、`gesture-player.service` 为 active，重启后加载安装目录代码（哈希匹配 a6c55b7），`ROS_DOMAIN_ID=12`、`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`。
- 手势日志：离线请求记录为 `Gesture dropped (offline): nod`（10:20、10:22、11:23），无离线队列/历史补播；当前 ROS 图中 `/agent_gesture/request` Publisher count=0（但日志显示请求源仍会周期性发送）。10:52:30 有一次在线请求进入 `Playing gesture: nod`，player 29 秒后记录 `Goal acceptance timed out; no goal handle is available to cancel.`，说明请求源仍可能成为并发控制源。

### 10.2 当前阻塞（未进入真机运动）

1. `gesture-bridge.service`、`gesture-player.service` 仍 active，请求源仍会发送 `nod`；未满足唯一控制/手势隔离。启动脚本因此返回 `PREFLIGHT_FAILED`，拒绝启动真机 MoveIt。
2. 尚未确认现场独立硬件急停/断电有效性、操作者在场、机械臂当前姿态/支撑/空间/空载、低速小范围目标，以及本轮运动授权。
3. 当前无 SDK/控制器进程，无法只读获取机械臂当前关节姿态；需现场目视确认，或在现场安全确认后启动控制栈读取。

### 10.3 进入真机验证前需要的现场确认

- 允许停止（不删除、不禁用）`gesture-bridge.service` 与 `gesture-player.service`，确认无发布者、无历史队列；
- 现场确认独立硬件急停/断电、机械臂支撑/空间/空载、当前姿态和人员安全；
- 操作者明确授权本轮三次连续 Plan and Execute，并通过 RViz 选择安全、低速、小范围、无碰撞目标；
- 异常时立即独立停止，不自动重试；本轮不执行抓取、不自动回零、不接入大模型直接运动。

## 11. 真机连续运动验证结果（2026-12-25）

### 11.1 启动与运行时确认

- 按授权停止 `gesture-bridge.service`、`gesture-player.service`（未删除、未禁用），确认无手势进程；重新执行 `start_sgr532_moveit_actual.sh --check` 得到 `PREFLIGHT_OK`。
- 通过 `start_sgr532_moveit_actual.sh` 启动真机 MoveIt + RViz；同一 `move_group` 进程（PID 131587）持续运行，RViz PID 131589、SDK、`ros2_control_node` 正常；环境为 `ROS_DOMAIN_ID=12`、`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`、`ROS_LOCALHOST_ONLY=0`。
- 运行时 `/proc/<pid>/maps` 确认 `move_group` 加载 overlay 的 `libmoveit_plan_execution.so`、`libmoveit_planning_scene_monitor.so`；RViz 加载 overlay 的 `libmoveit_motion_planning_rviz_plugin_core.so`、`libmoveit_motion_planning_rviz_plugin.so`、`libmoveit_planning_scene_rviz_plugin_core.so`。
- RViz 成功启动并加载 `sgr_moveit.rviz`；展开 MotionPlanning 面板与 Joints 标签，确认 Planning Group `sagittarius_arm`、Velocity Scaling 0.10、Accel Scaling 0.10。按用户指示，实际运动改由直接 ROS 2 action 接口触发，未点击 RViz 的 Plan & Execute 按钮；RViz 全程保持运行，未崩溃。
- 安全预检：仅约束 `joint6` 的 `plan_only` 产生大幅其他关节运动（joint1 最大 2.1576 rad、joint3 最大 1.0629 rad 等），未执行；改为同时约束 6 个关节（其余关节保持在当前值±0.03 rad，joint6±0.01 rad）后，`plan_only` 轨迹 5 点、各关节最大偏移均不超过 0.047 rad，随后才执行。

### 11.2 三次真实 Plan and Execute

三次目标均为 `joint6` 的小幅变化（同时约束其余 5 关节在起始值±0.03 rad），速度/加速度缩放 0.10、规划尝试 10、规划时间 5.0 s。结果均为 `GoalStatus.STATUS_SUCCEEDED`（status=4）、`error_code=1`，同一 `move_group` 进程存活。

| 次数 | joint6 目标（rad） | 轨迹点数 | 轨迹最大关节偏移（rad） | 执行后 joint6（rad） | 到位/进程 |
|---|---|---|---|---|---|
| 1 | -0.10 | 5 | j1 0.0058, j2 0.0063, j3 0.0017, j4 0.0142, j5 0.0242, j6 0.0480 | -0.1082 | reached=True, alive=True |
| 2 | -0.20 | 6 | j1 0.0014, j2 0.0229, j3 0.0109, j4 0.0022, j5 0.0128, j6 0.0974 | -0.1972 | reached=True, alive=True |
| 3 | -0.12 | 6 | j1 0.0211, j2 0.0016, j3 0.0058, j4 0.0112, j5 0.0007, j6 0.0838 | -0.1361 | reached=True, alive=True |

起始关节状态：joint1=-0.1798、joint2=0.4433、joint3=0.0750、joint4=0.0768、joint5=-1.6546、joint6=-0.1518 rad。三次执行后关节状态持续更新，收尾读取 joint6=-0.1134 rad（位于目标容差内），所有关节均在 URDF 限位内。

日志证据：`/tmp/nxm_real_run_20261225.log`（已归档为 `docs/evidence/20261225_real_moveit_run.log`）中同一进程连续出现 3 次 `Received request`、3 次 `Goal reached, success!`、3 次 `Completed trajectory execution with status SUCCEEDED ...`、3 次 `Solution was found and executed.`；无 `free(): invalid pointer`、无 `process has died`、无 ERROR（错误扫描为空）。最终 `move_group` PID 仍为 131587。

直接动作测试客户端：`tools/sgr532/real_moveit_test_client.py`（支持 `plan-check` 与授权后的 `run`；仅用于本轮验证与复现，不是生产控制器）。

### 11.3 当前可复用运动接口

启动后的现场接口：

- `/move_action` — `moveit_msgs/action/MoveGroup`（本轮三次 Plan and Execute 使用）
- `/execute_trajectory` — `moveit_msgs/action/ExecuteTrajectory`
- `/sgr532/arm_controller/follow_joint_trajectory` — `control_msgs/action/FollowJointTrajectory`
- `/sgr532/gripper_controller/follow_joint_trajectory` — `control_msgs/action/FollowJointTrajectory`
- `/recognize_objects` — `object_recognition_msgs/action/ObjectRecognition`

### 11.4 收尾状态与下一阶段

- `gesture-bridge.service` 与 `gesture-player.service` 保持停止（未删除、未禁用），无手势进程；后续真机运动期间不应恢复手势服务，除非另行授权。
- MoveIt、RViz、SDK、`ros2_control_node` 在验证结束时仍保持运行并维持当前关节位置；本轮未触发急停，未执行夹爪动作、自动回零、自主抓取或大模型直接运动控制。
- 基于本轮结果，基础 `move_group` 连续规划执行链路已可用于进入夹爪与固定点位示教阶段；下一阶段仍需按现场安全流程确认夹爪动作空间、速度/限值、示教点位和授权，不能把本轮结果视为夹爪或视觉抓取已验证。
