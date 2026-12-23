#!/usr/bin/env python3
"""Read-only SGR532 offline configuration consistency checks."""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import re
import sys
from pathlib import Path

import yaml

ARM_JOINTS = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]
DECLARED_JOINTS = ARM_JOINTS + ["joint_gripper_left", "joint_gripper_right"]
REQUIRED_PARAMS = ("group_name", "gripper_name", "joint_states_topic")


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def check_xacro(xacro: Path, installed: Path | None) -> dict:
    text = xacro.read_text(encoding="utf-8")
    missing = [
        name
        for name in REQUIRED_PARAMS
        if f'<param name="{name}">' not in text
    ]
    joints = re.findall(r'<joint\s+name="([^"]+)"', text)
    velocity_states = re.findall(
        r'<state_interface\s+name="([^"]+)"\s*/>', text
    )
    unexpected_states = [
        name for name in velocity_states if name not in {"position"}
    ]
    ok = (
        "<plugin>sgr_ros_control/SgrHardwareInterface</plugin>" in text
        and not missing
        and joints == DECLARED_JOINTS
        and not unexpected_states
    )
    result = {
        "check": "control.urdf.xacro",
        "ok": ok,
        "missing_required_params": missing,
        "declared_joints": joints,
        "unexpected_state_interfaces": unexpected_states,
        "sha256": _sha256(xacro),
    }
    if installed is not None:
        same = installed.exists() and _sha256(installed) == result["sha256"]
        result["installed_xacro"] = str(installed)
        result["installed_matches_source"] = same
        result["ok"] = result["ok"] and same
    return result


def check_sdk_yaml(path: Path) -> dict:
    data = yaml.safe_load(path.read_text(encoding="utf-8"))
    joint_num = data.get("joint_num")
    sleep = data.get("sleep")
    names = data.get("joint_names")
    errors: list[str] = []
    if not isinstance(joint_num, int) or joint_num != 6:
        errors.append("joint_num must be 6")
    if not isinstance(sleep, list) or len(sleep) != 6:
        errors.append("sleep must contain 6 values")
    elif not all(
        isinstance(value, (int, float)) and math.isfinite(float(value))
        for value in sleep
    ):
        errors.append("sleep values must all be finite")
    if not isinstance(names, list) or len(names) < 6 or names[:6] != ARM_JOINTS:
        errors.append("joint_names must start with joint1..joint6")
    return {
        "check": "sgr532.yaml",
        "ok": not errors,
        "errors": errors,
        "sleep_values": sleep,
    }


def _controller_joints(document: dict, controller: str) -> list[str]:
    def walk(node):
        if not isinstance(node, dict):
            return None
        for key, value in node.items():
            key = str(key)
            if key == controller or key.endswith("/" + controller):
                if isinstance(value, dict) and "ros__parameters" in value:
                    return list(
                        value["ros__parameters"].get("joints", [])
                    )
            found = walk(value)
            if found is not None:
                return found
        return None

    found = walk(document)
    return found if found is not None else []


def check_controllers(path: Path) -> dict:
    document = yaml.safe_load(path.read_text(encoding="utf-8"))
    arm_joints = _controller_joints(document, "arm_controller")
    gripper_joints = _controller_joints(document, "gripper_controller")
    errors: list[str] = []
    if arm_joints != ARM_JOINTS:
        errors.append("arm_controller must control joint1..joint6")
    if gripper_joints != ["joint_gripper_left"]:
        errors.append("gripper_controller must control only joint_gripper_left")
    return {
        "check": "sgr532_ros_controllers.yaml",
        "ok": not errors,
        "errors": errors,
        "arm_controller_joints": arm_joints,
        "gripper_controller_joints": gripper_joints,
    }


def check_moveit_controllers(path: Path) -> dict:
    document = yaml.safe_load(path.read_text(encoding="utf-8"))
    names = list(document.get("controller_names", []))
    errors: list[str] = []
    if names != ["/sgr532/arm_controller", "/sgr532/gripper_controller"]:
        errors.append("controller_names must be the two /sgr532 JTC actions")
    expected = {
        "/sgr532/arm_controller": ARM_JOINTS,
        "/sgr532/gripper_controller": ["joint_gripper_left"],
    }
    for controller, joints in expected.items():
        entry = document.get(controller, {})
        if entry.get("action_ns") != "follow_joint_trajectory":
            errors.append(f"{controller} must use follow_joint_trajectory")
        if entry.get("type") != "FollowJointTrajectory":
            errors.append(f"{controller} must use FollowJointTrajectory")
        if entry.get("joints") != joints:
            errors.append(f"{controller} joint mapping mismatch")
    return {
        "check": "sgr532_controllers.yaml",
        "ok": not errors,
        "errors": errors,
        "controller_names": names,
    }


def check_gesture_policy(root: Path) -> dict:
    node = root / "src/gesture_bridge/gesture_bridge/node.py"
    policy = root / "src/gesture_bridge/gesture_bridge/policy.py"
    text = node.read_text(encoding="utf-8") if node.exists() else ""
    errors: list[str] = []
    if not policy.exists():
        errors.append("gesture_bridge policy module missing")
    if "pending_gestures" in text:
        errors.append("legacy unbounded pending_gestures path still present")
    if "allow_queue" not in text or "policy.on_request" not in text:
        errors.append("node is not using the bounded policy")
    return {"check": "gesture_bridge_policy", "ok": not errors, "errors": errors}


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--root",
        type=Path,
        default=Path(__file__).resolve().parents[2],
        help="SGR532 workspace root",
    )
    parser.add_argument(
        "--installed-xacro",
        type=Path,
        default=None,
        help="optional installed control.urdf.xacro for drift comparison",
    )
    args = parser.parse_args()
    root = args.root.resolve()
    checks = [
        check_xacro(
            root
            / "src/Sag_Bringup/sagittarius_descriptions/urdf/control.urdf.xacro",
            args.installed_xacro,
        ),
        check_sdk_yaml(
            root / "src/Sag_Bringup/sdk_sagittarius_arm/cfg/sgr532.yaml"
        ),
        check_controllers(
            root
            / "src/Sag_Moveit/sagittarius_moveit/config/controllers/sgr532_ros_controllers.yaml"
        ),
        check_moveit_controllers(
            root
            / "src/Sag_Moveit/sagittarius_moveit/config/controllers/sgr532_controllers.yaml"
        ),
        check_gesture_policy(root),
    ]
    print(json.dumps({"ok": all(item["ok"] for item in checks), "checks": checks},
                     ensure_ascii=False, indent=2))
    return 0 if all(item["ok"] for item in checks) else 1


if __name__ == "__main__":
    sys.exit(main())
