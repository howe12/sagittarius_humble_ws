#!/usr/bin/env python3
"""SGR532MotionAPI 简短示例（只读默认；运动调用须现场授权后取消注释）。

运行前在终端设置（不要在本脚本 import rclpy 之后才设置）:
  source /opt/ros/humble/setup.bash
  source /home/leo/Music/sagittarius_humble_ws/install/setup.bash
  export ROS_DOMAIN_ID=12
  export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
  export ROS_LOCALHOST_ONLY=0
  python3 /home/leo/Music/sagittarius_humble_ws/tools/sgr532/sgr532_motion_api_example.py
"""

from __future__ import annotations

import os
import sys
from pathlib import Path

WORKSPACE = Path(
    os.environ.get("SGR532_WORKSPACE", "/home/leo/Music/sagittarius_humble_ws")
)
sys.path.insert(0, str(WORKSPACE / "tools" / "sgr532"))

from sgr532_motion_api import SGR532MotionAPI  # noqa: E402


def main() -> None:
    with SGR532MotionAPI() as api:
        print("robot:", api.get_robot_state()["robot_model"])
        print("joints:", api.get_joint_positions())
        print("end_effector_pose:", api.get_end_effector_pose())

        # ↓↓↓ 以下均会保存/发送运动命令；现场确认并授权后才可取消注释 ↓↓↓
        # saved = api.save_pose("teach_a")
        # print("saved:", saved)
        # print("move:", api.move_to_saved_pose("teach_a"))
        # print("gripper_close:", api.gripper_close())
        # print("gripper_open:", api.gripper_open())
        # print("stop_motion:", api.stop_motion())


if __name__ == "__main__":
    main()
