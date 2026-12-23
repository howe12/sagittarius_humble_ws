# gestures.yaml 修改说明

## 修改日期
2026-03-17

## 修改原因
thinking 和 breathing 动作设置为 `loop: true`，会导致无限循环执行，使机械臂失控并发生碰撞。

## 修改内容
1. 将 `thinking` 动作的 `loop: true` 改为 `loop: false`
2. 将 `breathing` 动作的 `loop: true` 改为 `loop: false`
3. 在 `thinking` 序列末尾添加 `home` 归位
4. 在 `breathing` 序列末尾添加 `home` 归位

## 原文件备份
gestures.yaml.bak

## 修复后验证
需要重启 gesture_player 使配置生效：
```bash
pkill -f gesture_player
ros2 run sagittarius_robot_control gesture_player
```
