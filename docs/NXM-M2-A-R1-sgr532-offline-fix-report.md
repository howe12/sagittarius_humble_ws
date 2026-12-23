# NXM-02-Sagittarius / M2-A-R1 SGR532 离线驱动修复与真机准入准备

> 日期：2026-12-24（Asia/Shanghai）
> 基线：T01 审计提交 `742b7ecf0c90200dfc2126540565160c112beda1` + 2026-12-23 现场 A 只读快照
> 工作区：`/develop/IDEA/sgr532-driver-fix`（**独立副本，不是现场 `/home/leo/Music/sagittarius_humble_ws`**）
> 分支：`fix/sgr532-driver-safety`（基线快照分支 `snapshot/sgr532-live-a-20261223`，提交 `316045c`）
> 边界：**未连接真实串口、未启动真实机械臂驱动、未执行真实运动、未切换扭矩、未修改现场部署环境、未自动合并任何 PR。**

## 1. 变更摘要

在独立源码副本中处理了 7 类驱动/配置风险；测试均使用 Mock 数据、无串口设备、无真实机械臂驱动。

| 风险项 | 修复位置 | 关键变更 |
|---|---|---|
| 启动隐式运动 | `src/Sag_Bringup/sagittarius_toolbox/sgr_ros_control/src/sgr_hardware_interface.cpp` | 删除 `on_init()` 中发布 `sleep_pos` 命令；初始化仅读取一帧完整有限的 `joint_states` 并以其初始化状态/命令；`on_init` 不调用 publish；`write()` 仅在命令变化时发布 |
| 历史手势/命令队列重放 | `src/gesture_bridge/gesture_bridge/policy.py`、`node.py`、`src/Sag_Robot_Control/sagittarius_robot_control/gesture_player.py` | 离线请求直接丢弃，不再缓存；忙队列默认关闭，启用时带 TTL/上限；断连清空队列；`stop` 清队列且不发送 `home`；玩家取消当前 Action goal 并设置 1s 冷却忽略迟到 play；SDK 命令订阅队列深度 1 |
| sleep 数组/命令数组越界与 velocity 越界 | `src/Sag_Bringup/sdk_sagittarius_arm/src/sdk_sagittarius_arm_real.cpp`、`sgr_hardware_interface.cpp` | `sleep` 严格校验 `joint_num` 长度和有限值；group/single/`joint_states` 命令先校验长度/有限值；`joint_velocities`/`efforts` 不再导出；只导出 position 状态（8 关节）与 position 命令；拒绝声明 velocity state 的布局 |
| 夹爪 NaN/Inf/非法参数 | `sgr_hardware_interface.cpp`、`sdk_sagittarius_arm_real.cpp`、新增 `sgr_safety_utils.hpp`、`sdk_safety_utils.h` | 状态按关节名称严格映射，缺关节/NaN/Inf/重复/长度错误直接拒绝；右夹爪仅作状态映射，不单独生成命令；gripper 命令有限值及 short 溢出校验；硬参数缺失拒绝初始化 |
| 扭矩及控制权状态语义 | `sdk_sagittarius_arm_real.cpp`、`sdk_sagittarius_arm_common.cpp` | `control_torque` 仅接受精确 `open`（保持）和受 `allow_torque_release` 门控的 `release`/`close`，其他值（含空串）忽略；`InitArm` 返回锁扭矩结果；`torque_status` 仅在初始化/持有成功后为真；`exit_free_torque` 同时受 `allow_torque_release` 门控 |
| 取消与实际停止确认 | `sgr_hardware_interface.cpp`、`gesture_player.py`、T08/T09 Mock Adapter | `stop()` 取消 executor 并 join 更新线程；不释放扭矩、不声称物理停止；玩家 stop 只取消 Action（不发 `home`）；T08 已有 `stop_unconfirmed`/确认来源/hardware 拒绝 mock 确认测试；T09 Mock 的 `stop()` 明确 `physical_stop_confirmed=false` |
| xacro/src/install 参数一致性 | `src/Sag_Bringup/sagittarius_descriptions/urdf/control.urdf.xacro`、`tools/sgr532/verify_offline_config.py` | 将现场 A 的 dirty xacro 恢复到安装版一致的 HEAD 版本（`sha256=9d35d06c36fc57ee616bd8fcb7945b4ec03220618499e268ab77e21726047807`）：保留 3 个 hardware params，移除新增 velocity state；配置检查脚本当前全绿 |

新增纯逻辑头文件：

- `sgr_ros_control/include/sgr_ros_control/sgr_safety_utils.hpp`
- `sdk_sagittarius_arm/include/sdk_sagittarius_arm/sdk_safety_utils.h`

新增测试：

- `sgr_ros_control/test/test_sgr_safety_utils.cpp`（3）
- `sgr_ros_control/test/test_sgr_hardware_layout.cpp`（2）
- `sgr_ros_control/test/test_sgr_startup_no_motion.cpp`（1，启动集成测试）
- `sdk_sagittarius_arm/test/test_sdk_safety_utils.cpp`（4）
- `gesture_bridge/test/test_policy.py`（5）
- `Sag_Robot_Control/test/test_gesture_player_stop.py`（4）

## 2. 实际执行的构建与测试

磁盘检查：`/develop` 可用约 33 GiB（94% 已用），未下载大模型/仿真，仅构建相关包。

### 2.1 构建

```bash
cd /develop/IDEA/sgr532-driver-fix
source /opt/ros/humble/setup.bash
colcon build --packages-select sagittarius_common_msgs sgr_ros_control \
  sdk_sagittarius_arm gesture_bridge sagittarius_robot_control \
  --build-base build-fix --install-base install-fix
```

结果：5 个包构建成功；未构建内嵌 `moveit2` 全量源码，未启动任何 driver/launch。

### 2.2 功能测试

| 测试 | 结果 | 备注 |
|---|---|---|
| `test_sdk_safety_utils`（直接运行 `build-fix/...`） | **4/4 通过** | sleep/命令/状态数组、扭矩命令、夹爪换算 |
| `test_sgr_safety_utils` | **3/3 通过** | 名称映射、有限值、position-only 接口、命令构造 |
| `test_sgr_hardware_layout` | **2/2 通过** | 8 个 position 状态/命令指针；拒绝 velocity state 与非法布局 |
| `test_load_sgr_hardware_interface` | **1/1 通过** | 既有加载测试 |
| `test_sgr_startup_no_motion`（隔离 `ROS_DOMAIN_ID=91`） | **1/1 通过** | 伪 `get_robot_info` 服务 + `/joint_states` 发布；`on_init` 后 150ms 内 `/commands/joint_group`、`/commands/joint_single` 计数均为 0；未变化的首次 `write()` 也不发布；缺失必填 hardware param 返回 ERROR |
| `gesture_bridge` policy unittest | **5/5 通过** | 离线丢弃、忙队列 opt-in/TTL/去重、stop 清空、重连不补播 |
| `Sag_Robot_Control` stop unittest（系统 Python + ROS 2 Humble） | **4/4 通过** | stop 只请求取消、不发送 home/pose/sequence/loop；冷却期忽略迟到 play |
| 手势节点离线冒烟（隔离域 94） | 通过 | 离线 `nod` 请求日志为 `Gesture dropped (offline)`，pending=0 |
| 手势播放器 stop 冒烟（隔离域 95） | 通过 | `stop_playing()` 可用，active goal 清空，无运动发送 |
| `tools/sgr532/verify_offline_config.py --installed-xacro ...` | **全部通过** | xacro 参数/8 关节/无 velocity state；source 与安装快照 SHA-256 一致；sgr532.yaml、两个控制器 YAML、手势策略检查通过 |

> 说明：`colcon test` 会附带既有 ament lint（版权头、uncrustify/cpplint 等）；原工作区这些 lint 本身即不干净，且本独立副本未做全仓格式清理。因此功能验收采用直接执行 gtest 二进制与 Python unittest；未将 lint 失败表述为通过。测试环境混用 miniconda 的 `libstdc++` 会导致 ROS 二进制报 `GLIBCXX_3.4.30`，上述运行通过设置 `LD_LIBRARY_PATH=/usr/lib/x86_64-linux-gnu:/opt/ros/humble/lib:...` 解决，未修改系统库。

### 2.3 ASan/UBSan

使用独立构建目录 `build-fix-asan` / `install-fix-asan`：

```bash
colcon build --packages-select sagittarius_common_msgs sgr_ros_control sdk_sagittarius_arm \
  --build-base build-fix-asan --install-base install-fix-asan \
  --cmake-args -DCMAKE_BUILD_TYPE=Debug \
  '-DCMAKE_CXX_FLAGS=-fsanitize=address,undefined -fno-omit-frame-pointer -g -O1' \
  '-DCMAKE_C_FLAGS=-fsanitize=address,undefined -fno-omit-frame-pointer -g -O1' \
  '-DCMAKE_EXE_LINKER_FLAGS=-fsanitize=address,undefined' \
  '-DCMAKE_SHARED_LINKER_FLAGS=-fsanitize=address,undefined'
```

结果：

- `test_sdk_safety_utils`、`test_sgr_safety_utils`、`test_sgr_hardware_layout`、`test_load_sgr_hardware_interface`、`test_sgr_startup_no_motion` 在 ASan/UBSan 构建下全部通过（无本项目内存/UB 报告）。
- 启动集成测试首次运行触发 ROS 2 `rcutils_string_map_init` 的 `new-delete-type-mismatch` 报告（位于系统 rcutils 分配器，不是本改动代码）；使用 `ASAN_OPTIONS=detect_leaks=0:new_delete_type_mismatch=0` 后通过，并记录为已知环境噪声，不隐藏代码侧 sanitizer 判据。

### 2.4 T08/T09 已有离线回归（NXMind）

- PR #44（T08）：29 项新增/102 项全量通过；覆盖断连、控制器未激活、状态过期、取消/超时 `stop_unconfirmed`、hardware 拒绝 mock 确认。
- PR #45（T09）：14 项新增/87 项全量通过；覆盖 SGR532 无隐式启动发布、数组越界、NaN/Inf、夹爪镜像、stop 不释放扭矩。
- 上述两 PR 均保持 OPEN，未合并。

## 3. 风险关闭矩阵

| ID | 风险 | 离线状态 | 证据/测试 | 仍存在的阻塞或后续 |
|---|---|---|---|---|
| R1 | 启动隐式睡眠位置运动 | **离线关闭（待真机验证）** | `test_sgr_startup_no_motion`、T09 Mock 启动不发布 | 真实 SDK/controller_manager 启动行为需 T12 S-1 验证 |
| R2 | 历史手势/命令队列补播 | **离线缓解；部分关闭** | policy 5 项、player 4 项、SDK 命令订阅深度 1、离线/停止冒烟 | 真实 Action 反馈与 `is_playing` 仍是保守 1s 忙标记；缺少 Runtime/Supervisor 门控；T18 控制权与时长/TTL 需集成评审；现场服务隔离仍需操作 |
| R3 | sleep 数组及 group 命令越界、joint_velocities 越界 | **离线关闭** | SDK 4 项 + sgr utils 3 项 + layout 2 项 + ASan/UBSan | 固件帧协议/未知命令、PublishJointStates 帧边界仍需真机只读复核 |
| R4 | 夹爪 NaN/Inf、非法参数、状态映射 | **离线关闭（真机单位未校准）** | layout/startup/SDK 测试；名称映射、有限值、short 溢出 | 实际夹爪距离/角度单位、反馈来源、左右是否独立传感器尚未真机验证 |
| R5 | 扭矩角色/控制权状态语义 | **部分关闭** | `test_sdk_safety_utils` 的精确命令解析与门控测试；`allow_torque_release` 默认 false；exit_free_torque 双层门控 | 无硬件扭矩状态反馈；无软件急停；无 T18 控制权申请/交接实现；`/sgr532/control_torque` 旧消息兼容需评审；真实释放语义 INVALID 真机验证 |
| R6 | cancel 与物理停止确认 | **离线语义关闭；物理层未关闭** | T08 cancel/timeout/unconfirmed/hardware-mock 拒绝；T09 stop 不声称物理停止；player stop 不发 home；driver stop 不释放扭矩 | 无硬件急停输入/物理停止反馈；取消仅到控制器 Action；首次真机必须依赖独立硬件急停；S-2/S-4/S-5/S-6 未执行 |
| R7 | xacro/src/install 参数漂移 | **离线关闭（仅源码副本）** | config check 全绿；source xacro 与 install 快照 SHA-256 相同 | 现场 A 的 dirty 源码与 install 未被修改；实际部署/重装须维护者评审后在独立构建完成；`gesture_player.py` 源码/install 仍存在旧版循环间隔差异，需部署评审 |
| R8 | 串口映射/RMW/现场队列 | **未关闭（场景阻塞）** | PRE 调查与 T09 文档 | 需现场授权完成手势隔离、队列清空、稳定 serial_port by-id、`ROS_DOMAIN_ID=12` + `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` 环境验证；本轮未执行 |

## 4. 首次真机上电及启动前逐项检查表（T12-Gate 准备）

> 当前仍为 **NO-GO**。下表是准备用检查表，不代表任何一项已获真机授权或已现场验证。A/B 分区和“软件自动验证”仅表示可在离线/只读环境复核。

### A. 现场操作者/负责人必须确认（不可由软件自动替代）

| # | 检查项 | 通过标准 | 当前状态 |
|---|---|---|---|
| A1 | 真机测试授权 | T12-Gate 记录、操作者/测试负责人/时间/范围明确，用户或授权负责人同意本次测试 | 未授权 |
| A2 | 硬件急停/断电 | 独立硬件急停可达、已测试有效、断电流程明确；不依赖 ROS/模型/网络 | 未现场确认 |
| A3 | 场地与姿态 | 机械臂空载/低位或可靠支撑、无碰撞空间、周边无人、限速限幅和力矩限制评审通过 | 未确认 |
| A4 | 控制权 | 操作者唯一；PICO/遥操作/手势/其他进程不并行向同一设备发命令；人工接管方式明确 | 未确认 |
| A5 | 手势服务隔离 | 请求生产者停止；`gesture-bridge`/`gesture-player` 仅按授权 `stop`（不删除）；确认 inactive、无发布者、pending 队列为空 | 未执行 |
| A6 | 串口与工作区 | 唯一 `2e88:4603` + by-id 匹配；无占用/权限正确；启动包装器传入 by-id；现场 A/B 未被覆盖；日志路径明确 | 未执行 |
| A7 | ROS 环境 | 驱动/控制栈进程显式 `ROS_DOMAIN_ID=12` + `rmw_cyclonedds_cpp`；用 `/proc/<pid>/environ` 验证；旧 FastDDS daemon 不作为在线证据 | 未执行 |
| A8 | 急停/回退演练 | 明确异常运动第一动作=硬件急停/断电；操作中止顺序、现场人员呼叫、日志保存和恢复流程 | 未执行 |
| A9 | 测试前静态检查 | T12-Gate 清单签署；现场负责人确认 P0 项与 R2/R5/R6 剩余项的风险接受/缓解方案 | 未满足 |

### B. 软件/离线可自动验证（本轮已有或可重复执行）

| # | 自动检查 | 通过标准 | 本轮结果 |
|---|---|---|---|
| B1 | 配置一致性脚本 | xacro 有 3 个 hardware params、8 关节、无 velocity state；source/install xacro 一致；sgr532.yaml sleep 6 项；控制 YAML 映射正确 | 通过（T09-PRE 快照）；现场需复核 |
| B2 | C++ 安全工具测试 | sleep/group/state 长度、有限值、扭矩解析、夹爪换算 | 通过（4+3 项） |
| B3 | 接口布局测试 | 8 个 position 状态/命令导出；拒绝 velocity state、重复/缺关节 | 通过（2 项） |
| B4 | 无隐式启动运动测试 | `on_init` 与首次未变化 `write()` 均无 `/commands/joint_group`、`/commands/joint_single` 发布；缺参数拒绝 | 通过（1 项，隔离域） |
| B5 | 夹爪/状态异常 | 缺关节、NaN、Inf、长度、重复名拒绝；右夹爪派生不参与命令 | 通过（T09 Mock 14 项 + T08 29 项覆盖相关） |
| B6 | 取消/停止确认语义 | 未确认停止保持 `stop_unconfirmed`，仅明确来源可确认；hardware 拒绝 mock 来源 | 通过（T08） |
| B7 | 手势队列回放 | 离线不入队、断连清空、stop 清队列、重连不补播、player stop 不发 home | 通过（5+4 项 + 冒烟） |
| B8 | ASan/UBSan | 相关 C++ 测试无本项目内存/UB 报告 | 通过（启动测试对系统 rcutils 分配器噪声做已知 suppress） |

### C. 首次上电/启动序列（仅计划，本轮未执行）

1. 现场确认急停/断电、支撑/场地、操作者与控制权，保存当前服务/串口/图/日志快照。
2. 隔离手势服务、确认队列空、无请求生产者；确认驱动启动环境为 domain 12 + CycloneDDS。
3. 首次上电只做系统/串口只读检查（by-id、VID/PID、占用、权限），不运行 `onekey.sh`、不发运动。
4. **S-1（无轨迹启动）**：在硬件急停/操作者/限速条件下启动修复版驱动/控制器，观察并记录是否出现任何 `/commands/joint_group`/`joint_single` 发布或机械臂运动；状态/时间戳/控制器加载记录保存。只要出现未预期命令/运动，立即硬件急停/断电并终止。
5. S-1 通过且 T12-Gate 签字后，才按预批准的低速/小范围轨迹执行 S-2 等受控试验；任何取消、停止、断连试验必须带硬件急停与人工接管。
6. 保存日志、回执、时间线；异常时不重启手势服务、不直接再次运动；由负责人复盘后才可继续。

## 5. 剩余阻塞项与首次真机准入建议

**剩余阻塞**：

1. 无真机串口/驱动启动验证；无真实控制器/`joint_states`/Action/MoveIt 反馈验证。
2. 无硬件急停/断电可达性与有效性现场确认；无现场操作者/控制权/场地/限速确认；T12-Gate 未通过。
3. 手势服务仍在现场运行并有离线队列历史，尚未隔离；串口稳定映射、RMW/domain 启动包装器未现场实施。
4. 现场 A/B 工作区及其 dirty 源码/install 未被修改或重新构建；独立修复分支尚未经机器人工程维护者评审/部署。
5. `control_torque` 释放仍缺少真实硬件扭矩状态反馈；`StopArmLock` 仍无物理停止语义；`gesture_player.py` 源码与现场 install 版本差异未部署修复。
6. `gesture_bridge` 的播放完成仍使用保守 1s 忙标记，未接入真实 Action 反馈；T18 控制权/人工接管与 NXMind Runtime 尚未集成。
7. 现场 `ROS_DOMAIN_ID=12`/CycloneDDS 与旧 FastDDS daemon 归属未最终确认。

**首次真机准入建议**：

- 保持 **NO-GO**，直到 A1–A9 全部由现场/授权负责人确认并由 T12-Gate 签署；
- 将本报告与独立分支 `fix/sgr532-driver-safety`（及 PR #44/#45）提交独立评审；先完成 B1–B8 在修复部署包的复核；
- 评审通过后，先按 C 步进行**只读上电/S-1 无轨迹启动**，确认无隐式命令/运动，再进行 T12 批准的最小受控运动；
- 任何物理停止/急停验证不得用软件 `control_torque`、取消 Action 或 `/robot_gesture/stop` 替代，必须使用独立硬件急停/断电与现场操作者。
