# gesture_bridge 修改说明

- 日期: 2026-12-23
- 原因: bridge 只能通过关键词/intent 映射，中性或不含关键词的用户消息会报
  "Could not map request"，导致手势链路在正常场景下经常静默失败。
  且 gesture agent 的职责是输出动作名，但原实现发布的是用户消息原文，两端契约不一致。

## 修改内容

### `gesture_bridge/node.py`

1. `__init__` 新增 `self.valid_gestures = {'nod', 'thinking', 'shake_head', 'breathing', 'none'}`
   —— 动作名与 `Sag_Robot_Control/config/gestures.yaml` 的动作库保持一致。

2. `map_to_gesture()` 新增第 0 优先级分支：请求内容 strip 后小写，若**整体等于**
   某个合法动作名则直接返回该动作（`none` 返回空串，表示忽略、不产生动作）。

   匹配优先级变为：
   1. 直接动作名（nod/thinking/shake_head/breathing/none）
   2. `keywords` 正则（旧行为，保持不变）
   3. `intent` 映射（旧行为，保持不变）
   4. `emotion` 映射（旧行为，保持不变）

   旧路径完全保留，向后兼容。

3. `on_request()` 区分「显式 none」与「映射失败」：
   payload 恰好是 `none` 时记 info 日志 `No gesture requested (explicit none)`，
   不再记 warn `Could not map request` —— 前者是正常结果，后者才是真异常。
   新增辅助方法 `is_explicit_none()`。

4. `on_stop()` 同时清空待播队列：
   原来只置 `is_playing = False`，已排队的动作仍会在机械臂上线后陆续播出来 ——
   "停止"必须意味着"全部停止"。现在 stop 会把 `pending_gestures` 排空，
   日志附带 `flushed N pending gesture(s)`。

5. `_queue_gesture()` 去重：
   机器人离线时同一手势会不断堆积（每次心跳一个 nod），
   机械臂一上线就会连播一串相同动作。现在只保留每个手势的**最新一次**，
   队列上限 10 的兜底逻辑保持不变。

   ⚠️ 实现注意：这里**不能**持有 `pending_gestures.mutex` 再调用
   `get_nowait()` / `put_nowait()` —— 它们内部会去获取同一把**不可重入**的锁，
   会直接死锁（表现为收到请求但没有 "Gesture queued" 日志，回调线程卡死）。
   正确做法是直接用 `get_nowait()` / `put_nowait()` 逐个取出再放回，不额外持锁。

### `config/emotion_gesture_map.yaml`

关键词按**事件结果**组织，与 `agents/gesture/SOUL.md` 的判定表保持一致：

```yaml
keywords:
  # 失败/异常 → shake_head（必须排在成功类之前）
  "不通过|未通过|失败|有异常|检测到异常|报错|故障":
    shake_head
  # 成功/巡检通过 → nod
  "(?<!不)(?<!未)通过|正常|无异常|巡检完成|检查完成|一切正常|状态良好|已修复|搞定":
    nod
  "怎么办|如何|怎么|求助|能不能|为什么":
    thinking
  "不知道|不懂|不会":
    shake_head
  "舒服|放松|休息|累了":
    breathing
  "太棒了|真好|优秀|点赞": nod
  "你好|您好": nod
  "再见|拜拜": nod
```

**两个关键点**
1. **顺序很重要**：`keywords` 按 YAML 顺序逐条匹配，先命中先返回。
   「失败」类必须排在「成功」类之前 —— 否则 `"测试不通过"` 会因为含
   "通过"二字被判成 nod，方向完全反了。
2. **否定后顾** `(?<!不)(?<!未)` 额外排除「不通过 / 未通过」，
   与顺序保障形成双保险。

- 备份：`config/emotion_gesture_map.yaml.20261223.bak`、`emotion_gesture_map.yaml.20261223-2.bak`

## 备份

- 原文件备份: `gesture_bridge/node.py.20261223.bak`

## 配套改动（不在本目录）

- `~/.openclaw/workspace/agents/gesture/SOUL.md`
  —— 明确要求发布**动作名本身**而非用户消息原文，并给出正确/错误示例；
  同时说明 bridge 已由 systemd 常驻托管，agent 不需要手动启动节点。

## 验证

```bash
# 重编译（symlink-install，会直接生效）
cd ~/Music/sagittarius_humble_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select gesture_bridge --symlink-install
systemctl --user restart gesture-bridge.service

# 直接动作名
ros2 topic pub --once /agent_gesture/request std_msgs/msg/String "{data: 'nod'}"
# → Received gesture request: nod / Gesture queued: nod

# 旧关键词路径（回归）
ros2 topic pub --once /agent_gesture/request std_msgs/msg/String "{data: '太棒了'}"
# → Gesture queued: nod

# none 应当被忽略
ros2 topic pub --once /agent_gesture/request std_msgs/msg/String "{data: 'none'}"
# → No gesture requested (explicit none): none（预期行为，不产生动作，不报警）

# 巡检通过 → nod
ros2 topic pub --once /agent_gesture/request std_msgs/msg/String "{data: '巡检完成，一切正常'}"
# → Gesture queued: nod

# 巡检失败 → shake_head（不被「通过」误伤）
ros2 topic pub --once /agent_gesture/request std_msgs/msg/String "{data: '测试不通过'}"
# → Gesture queued: shake_head

# stop 会清空待播队列
ros2 topic pub --once /robot_gesture/stop std_msgs/msg/Empty "{}"
# → Received stop command, gesture interrupted, flushed 2 pending gesture(s)

# 队列去重：连发 4 次 nod + 1 次 thinking → 队列只留 2 项
# → Gesture queued: nod, queue size: 1
# → Gesture queued: thinking, queue size: 2
```

## 备注

- 机械臂 action server (`/sgr532/arm_controller/follow_joint_trajectory`) 当前 offline，
  所以手势只入队不执行；机械臂上线后队列自动补播。
- 队列上限 10，满则丢弃最旧。
