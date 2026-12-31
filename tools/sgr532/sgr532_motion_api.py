#!/usr/bin/env python3
"""SGR532 real-arm motion and fixed-pose teaching API.

This module is a thin, standalone Python API over the already-running
SGR532 MoveIt / ros2_control stack.  It does not rebuild or modify MoveIt.

Safety rules implemented here:
  * Arm motion is planned in two phases: full six-joint plan-only first,
    complete trajectory validation second, then execution of exactly the
    validated trajectory via /execute_trajectory (no replanning).
  * A MoveGroup request with a single-joint-only goal is never accepted as
    an arm motion target; arm goals always constrain joint1..joint6.
  * Timeouts cancel the active goal, read back actual joint state and never
    retry automatically.
  * stop_motion cancels the active API goal and returns actual measured state.
    It is a software cancellation request, not a replacement for the
    independent hardware emergency stop.
  * The gripper command is restricted to the SDK-effective range derived from
    the deployed SDK/config/feedback conversion.  The wider URDF/SRDF range
    must not be used blindly until an authorized empty-gripper test confirms it.
"""

from __future__ import annotations

import json
import math
import os
import re
import tempfile
import threading
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Dict, Mapping, Optional, Tuple

import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformException, TransformListener

try:
    from trajectory_msgs.msg import JointTrajectoryPoint
except ImportError:  # pragma: no cover - present in ROS 2 Humble runtime
    JointTrajectoryPoint = None


ROBOT_MODEL = "sgr532"
REFERENCE_FRAME = "sgr532/base_link"
EE_FRAME = "sgr532/link_grasping_frame"

ARM_JOINTS = (
    "joint1",
    "joint2",
    "joint3",
    "joint4",
    "joint5",
    "joint6",
)
GRIPPER_JOINTS = ("joint_gripper_left", "joint_gripper_right")
ALL_JOINTS = ARM_JOINTS + GRIPPER_JOINTS

JOINT_LIMITS_RAD = {
    "joint1": (-2.0, 2.0),
    "joint2": (-1.57, 1.40),
    "joint3": (-1.48, 1.80),
    "joint4": (-2.90, 2.90),
    "joint5": (-1.80, 1.60),
    "joint6": (-3.10, 3.10),
}

# URDF model geometry and limits (source: sgr532.urdf.xacro and STL meshes).
URDF_GRIPPER_LIMITS_M = (-0.034, 0.0)
GRIPPER_LINK_ORIGIN_Y_M = 0.033
GRIPPER_INNER_FACE_LOCAL_Y_M = 0.010
GRIPPER_MODEL_FULL_OPENING_M = 2.0 * (
    GRIPPER_LINK_ORIGIN_Y_M - GRIPPER_INNER_FACE_LOCAL_Y_M
)  # 0.046 m from URDF/STL bounding boxes

# SDK/config/feedback chain (sgr532.yaml, sdk_safety_utils.h, sdk_sagittarius_arm_real.cpp).
GRIPPER_SDK_RAW_LIMIT = 588
GRIPPER_FEEDBACK_M_PER_RAW = 0.026 / 900.0
GRIPPER_SDK_EFFECTIVE_MIN_M = -GRIPPER_SDK_RAW_LIMIT * GRIPPER_FEEDBACK_M_PER_RAW
GRIPPER_EFFECTIVE_RANGE_M = (GRIPPER_SDK_EFFECTIVE_MIN_M, 0.0)
GRIPPER_OPEN_POSITION_M = 0.0
# Conservative close target inside -0.01699 m; do not use URDF lower limit -0.034
# or SRDF close -0.028 until an authorized empty-gripper test validates them.
GRIPPER_CLOSE_POSITION_M = -0.016
GRIPPER_MOVE_DURATION_S = 2.0
GRIPPER_RESULT_TOL_M = 0.002

ARM_START_TOL_RAD = 0.02
ARM_PLAN_END_TOL_RAD = 0.02
# Final hardware acceptance: plan endpoint may be up to 0.01 rad from target
# (goal tolerance), and measured closed-loop tracking error is about 0.021 rad.
# A 0.03 rad acceptance gate covers the measured behavior while plan endpoint
# validation stays tighter at 0.02 rad.  See the M2 handoff document.
ARM_END_TOL_RAD = 0.03
ARM_GOAL_TOLERANCE_RAD = 0.01
ARM_STABLE_WINDOW_S = 0.25
ARM_STABLE_TOL_RAD = 0.001
ARM_SETTLE_TIMEOUT_S = 3.0
STATE_POLL_S = 0.1
MAX_ARM_VELOCITY_SCALING = 0.1
MAX_ARM_ACCELERATION_SCALING = 0.1
ARM_PLANNING_TIME_S = 5.0
ARM_PLANNING_ATTEMPTS = 10

DEFAULT_POSE_FILE = "/home/leo/Music/sagittarius_humble_ws/config/sgr532_saved_poses.json"
POSE_SCHEMA_VERSION = 1

_ARM_NAME_RE = re.compile(r"^[^/\\\x00]+$")


class SGR532APIError(RuntimeError):
    """Base error for API preconditions or transport failures."""


class SGR532PoseError(SGR532APIError):
    """Invalid pose name, pose store, or pose content."""


class SGR532TrajectoryError(SGR532APIError):
    """A planned trajectory failed the complete-arm validation."""


def utc_now() -> str:
    return datetime.now(timezone.utc).isoformat(timespec="seconds")


def _finite(value: Any, label: str) -> float:
    try:
        number = float(value)
    except (TypeError, ValueError) as exc:
        raise SGR532APIError(f"{label} is not numeric: {value!r}") from exc
    if not math.isfinite(number):
        raise SGR532APIError(f"{label} is not finite: {value!r}")
    return number


def _check_ros_env() -> None:
    domain = os.environ.get("ROS_DOMAIN_ID", "")
    rmw = os.environ.get("RMW_IMPLEMENTATION", "")
    local_only = os.environ.get("ROS_LOCALHOST_ONLY", "0")
    errors = []
    if domain != "12":
        errors.append(f"ROS_DOMAIN_ID='{domain}' (expected '12')")
    if rmw != "rmw_cyclonedds_cpp":
        errors.append(f"RMW_IMPLEMENTATION='{rmw}' (expected 'rmw_cyclonedds_cpp')")
    if local_only == "1":
        errors.append("ROS_LOCALHOST_ONLY='1' (expected '0' or unset)")
    if errors:
        raise SGR532APIError(
            "ROS environment mismatch: " + "; ".join(errors) +
            ". Source the SGR532 environment and export ROS_DOMAIN_ID=12, "
            "RMW_IMPLEMENTATION=rmw_cyclonedds_cpp, ROS_LOCALHOST_ONLY=0."
        )


def validate_pose_name(name: Any) -> str:
    if not isinstance(name, str) or not name.strip():
        raise SGR532PoseError("pose name must be a non-empty string")
    cleaned = name.strip()
    if len(cleaned) > 80:
        raise SGR532PoseError("pose name is too long (max 80 characters)")
    if not _ARM_NAME_RE.match(cleaned):
        raise SGR532PoseError("pose name must not contain path separators or NUL")
    if cleaned in (".", ".."):
        raise SGR532PoseError("invalid pose name")
    return cleaned


def validate_arm_joint_positions(
    joint_positions: Dict[str, Any],
    *,
    tolerance: float = 1e-6,
) -> Dict[str, float]:
    if not isinstance(joint_positions, dict):
        raise SGR532APIError("joint_positions must be a dict keyed by joint name")
    result: Dict[str, float] = {}
    for name in ARM_JOINTS:
        if name not in joint_positions:
            raise SGR532APIError(f"missing arm joint: {name}")
        value = _finite(joint_positions[name], name)
        lower, upper = JOINT_LIMITS_RAD[name]
        if value < lower - tolerance or value > upper + tolerance:
            raise SGR532APIError(
                f"{name}={value:.6f} outside URDF limits [{lower}, {upper}] rad"
            )
        result[name] = value
    return result


def gripper_raw_to_position(raw: float) -> float:
    """Match SDK feedback: -raw * 0.026 / 900 metres."""
    return -float(raw) * GRIPPER_FEEDBACK_M_PER_RAW


def gripper_position_to_raw(position_m: float) -> float:
    """Match SDK command: arm_set_gripper_linear_position(cmd*2) -> raw."""
    return -34620.0 * float(position_m)


def validate_gripper_target(position_m: float) -> float:
    value = _finite(position_m, "gripper target")
    lower, upper = GRIPPER_EFFECTIVE_RANGE_M
    if value < lower - 1e-6 or value > upper + 1e-6:
        raise SGR532APIError(
            f"gripper target {value:.6f} m outside SDK-effective range [{lower:.6f}, {upper:.6f}] m"
        )
    if gripper_position_to_raw(value) > GRIPPER_SDK_RAW_LIMIT + 1.0:
        raise SGR532APIError("gripper target exceeds SDK raw limit 588")
    return value


def gripper_nominal_state(position_m: float) -> str:
    value = float(position_m)
    if value >= GRIPPER_OPEN_POSITION_M - 0.0005:
        return "open"
    if value <= GRIPPER_CLOSE_POSITION_M + 0.001:
        return "closed"
    return "partial"


def _duration_seconds(duration: Any) -> float:
    sec = int(getattr(duration, "sec", 0))
    nanosec = int(getattr(duration, "nanosec", 0))
    if sec < 0 or nanosec < 0 or nanosec >= 1_000_000_000:
        raise SGR532TrajectoryError(
            f"invalid time_from_start duration sec={sec} nanosec={nanosec}"
        )
    return sec + nanosec * 1e-9


def _rpy_from_quaternion(x: float, y: float, z: float, w: float) -> Tuple[float, float, float]:
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)
    sinp = 2.0 * (w * y - z * x)
    if abs(sinp) >= 1.0:
        pitch = math.copysign(math.pi / 2.0, sinp)
    else:
        pitch = math.asin(sinp)
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


def validate_trajectory(
    trajectory: Any,
    start_joints: Dict[str, float],
    target_joints: Dict[str, float],
    *,
    start_tol: float = ARM_START_TOL_RAD,
    end_tol: float = ARM_PLAN_END_TOL_RAD,
) -> Dict[str, Any]:
    """Validate a complete six-arm-joint trajectory before execution.

    Rejects missing/extra joints, single-joint-only trajectories, non-finite
    positions, out-of-limit values, non-increasing times, bad start state and
    endpoint mismatch.  Returns metrics used for logging and result receipts.
    """

    jt = getattr(trajectory, "joint_trajectory", None)
    if jt is None:
        raise SGR532TrajectoryError("planned trajectory has no joint_trajectory")
    names = list(getattr(jt, "joint_names", []))
    points = list(getattr(jt, "points", []))
    if len(names) != len(ARM_JOINTS) or set(names) != set(ARM_JOINTS):
        raise SGR532TrajectoryError(
            f"trajectory must contain exactly joints {list(ARM_JOINTS)}; got {names}"
        )
    if len(points) < 2:
        raise SGR532TrajectoryError(
            f"trajectory must contain at least 2 points; got {len(points)}"
        )

    index = {name: i for i, name in enumerate(names)}
    start_checked = validate_arm_joint_positions(start_joints)
    target_checked = validate_arm_joint_positions(target_joints)

    times: list[float] = []
    rows: list[Dict[str, float]] = []
    for pi, point in enumerate(points):
        positions = list(getattr(point, "positions", []))
        if len(positions) != len(names):
            raise SGR532TrajectoryError(
                f"point {pi} has {len(positions)} positions, expected {len(names)}"
            )
        row: Dict[str, float] = {}
        for name in ARM_JOINTS:
            raw = positions[index[name]]
            value = _finite(raw, f"point {pi} {name}")
            lower, upper = JOINT_LIMITS_RAD[name]
            if value < lower - 1e-6 or value > upper + 1e-6:
                raise SGR532TrajectoryError(
                    f"point {pi} {name}={value:.6f} outside limits [{lower}, {upper}]"
                )
            row[name] = value
        rows.append(row)
        times.append(_duration_seconds(getattr(point, "time_from_start", None)))

    if times[0] < 0.0:
        raise SGR532TrajectoryError("negative trajectory start time")
    for i in range(1, len(times)):
        if times[i] <= times[i - 1]:
            raise SGR532TrajectoryError(
                f"trajectory times are not strictly increasing at point {i}: "
                f"{times[i - 1]} -> {times[i]}"
            )
    if times[-1] <= 0.0:
        raise SGR532TrajectoryError("trajectory has zero duration")

    for name in ARM_JOINTS:
        if abs(rows[0][name] - start_checked[name]) > start_tol:
            raise SGR532TrajectoryError(
                f"trajectory start {name}={rows[0][name]:.6f} differs from current "
                f"{start_checked[name]:.6f} by more than {start_tol}"
            )
        if abs(rows[-1][name] - target_checked[name]) > end_tol:
            raise SGR532TrajectoryError(
                f"trajectory end {name}={rows[-1][name]:.6f} differs from target "
                f"{target_checked[name]:.6f} by more than {end_tol}"
            )

    max_delta: Dict[str, float] = {}
    max_delta_at: Dict[str, Dict[str, Any]] = {}
    min_positions: Dict[str, float] = {}
    max_positions: Dict[str, float] = {}
    min_positions_at: Dict[str, Dict[str, Any]] = {}
    max_positions_at: Dict[str, Dict[str, Any]] = {}
    for name in ARM_JOINTS:
        values = [row[name] for row in rows]
        min_index = min(range(len(rows)), key=lambda index: values[index])
        max_index = max(range(len(rows)), key=lambda index: values[index])
        min_positions[name] = rows[min_index][name]
        max_positions[name] = rows[max_index][name]
        min_positions_at[name] = {
            "point_index": min_index,
            "time_from_start_s": times[min_index],
            "position_rad": rows[min_index][name],
        }
        max_positions_at[name] = {
            "point_index": max_index,
            "time_from_start_s": times[max_index],
            "position_rad": rows[max_index][name],
        }
        max_index_delta = max(
            range(len(rows)),
            key=lambda index: abs(rows[index][name] - start_checked[name]),
        )
        max_delta[name] = abs(
            rows[max_index_delta][name] - start_checked[name]
        )
        max_delta_at[name] = {
            "point_index": max_index_delta,
            "time_from_start_s": times[max_index_delta],
            "position_rad": rows[max_index_delta][name],
        }
    max_step = {name: 0.0 for name in ARM_JOINTS}
    for i in range(1, len(rows)):
        for name in ARM_JOINTS:
            step = abs(rows[i][name] - rows[i - 1][name])
            if step > max_step[name]:
                max_step[name] = step

    return {
        "point_count": len(points),
        "joint_names": names,
        "duration_s": times[-1],
        "start_joint_positions": rows[0],
        "end_joint_positions": rows[-1],
        "max_abs_delta_from_start_rad": max_delta,
        "max_abs_delta_from_start_at": max_delta_at,
        "max_abs_step_rad": max_step,
        "min_joint_positions": min_positions,
        "max_joint_positions": max_positions,
        "min_joint_positions_at": min_positions_at,
        "max_joint_positions_at": max_positions_at,
    }


def validate_allowed_joint_motion(
    metrics: Dict[str, Any],
    allowed_joint_names: Tuple[str, ...],
    *,
    tolerance: float = ARM_GOAL_TOLERANCE_RAD,
) -> Dict[str, float]:
    """Reject a trajectory that moves joints outside a reviewed joint scope."""

    if not isinstance(metrics, dict) or not isinstance(
        metrics.get("max_abs_delta_from_start_rad"), dict
    ):
        raise SGR532TrajectoryError("trajectory metrics are missing per-joint deltas")
    allowed = tuple(dict.fromkeys(str(name) for name in allowed_joint_names))
    if not allowed or any(name not in ARM_JOINTS for name in allowed):
        raise SGR532TrajectoryError(
            f"allowed_joint_names must be a non-empty subset of {list(ARM_JOINTS)}"
        )
    allowed_set = set(allowed)
    disallowed_drift: Dict[str, float] = {}
    for name in ARM_JOINTS:
        if name in allowed_set:
            continue
        value = float(metrics["max_abs_delta_from_start_rad"].get(name, 0.0))
        disallowed_drift[name] = value
    over = {
        name: value
        for name, value in disallowed_drift.items()
        if not math.isfinite(value) or value > tolerance
    }
    if over:
        detail = ", ".join(
            f"{name}={value:.6f}" for name, value in sorted(over.items())
        )
        raise SGR532TrajectoryError(
            "planned trajectory moves joints outside the allowed scope "
            f"{list(allowed)} (max_abs_delta_from_start_rad: {detail}; "
            f"tolerance={tolerance})"
        )
    return disallowed_drift


def validate_closed_loop_joint_motion(
    metrics: Dict[str, Any],
    allowed_joint_names: Tuple[str, ...],
    *,
    reference_joint_positions: Mapping[str, Any],
    current_joint_positions: Mapping[str, Any],
    tolerance: float = ARM_GOAL_TOLERANCE_RAD,
    max_correction_rad: float = ARM_END_TOL_RAD,
) -> Dict[str, Any]:
    """Validate a return plan that may correct existing non-target drift.

    ``allowed_joint_names`` remain unrestricted.  For every other joint the
    planned trajectory may move only inside the deviation from the reference
    pose that already exists in the current measured feedback
    (``max(tolerance, abs(current - reference))``).  A return plan can
    therefore correct closed-loop tracking drift but cannot make a non-target
    joint deviate farther from the reference than it already is.  The current
    drift must also be within the controller's already-accepted endpoint
    tolerance (``max_correction_rad``).  Hard joint limits remain enforced by
    :func:`validate_trajectory`.

    ``metrics`` must come from :func:`validate_trajectory` so that the minimum
    and maximum reached position of every joint is known.
    """

    for key in ("min_joint_positions", "max_joint_positions"):
        if not isinstance(metrics, Mapping) or not isinstance(metrics.get(key), Mapping):
            raise SGR532TrajectoryError(
                f"trajectory metrics are missing per-joint {key}"
            )
    allowed = tuple(dict.fromkeys(str(name) for name in allowed_joint_names))
    if not allowed or any(name not in ARM_JOINTS for name in allowed):
        raise SGR532TrajectoryError(
            f"allowed_joint_names must be a non-empty subset of {list(ARM_JOINTS)}"
        )
    reference = validate_arm_joint_positions(reference_joint_positions)
    current = validate_arm_joint_positions(current_joint_positions)
    if not math.isfinite(float(tolerance)) or float(tolerance) < 0.0:
        raise SGR532TrajectoryError("joint-scope tolerance must be a non-negative number")
    if not math.isfinite(float(max_correction_rad)) or float(max_correction_rad) < 0.0:
        raise SGR532TrajectoryError(
            "closed-loop correction limit must be a non-negative number"
        )

    min_positions = metrics["min_joint_positions"]
    max_positions = metrics["max_joint_positions"]
    min_at = metrics.get("min_joint_positions_at")
    max_at = metrics.get("max_joint_positions_at")
    if not isinstance(min_at, Mapping):
        min_at = {}
    if not isinstance(max_at, Mapping):
        max_at = {}

    allowed_set = set(allowed)
    current_deviation: Dict[str, float] = {}
    allowed_deviation: Dict[str, float] = {}
    max_deviation: Dict[str, float] = {}
    max_deviation_at: Dict[str, Dict[str, Any]] = {}
    current_over: list[str] = []
    plan_over: list[str] = []
    for name in ARM_JOINTS:
        if name in allowed_set:
            continue
        ref = float(reference[name])
        cur = float(current[name])
        try:
            low = float(min_positions[name])
            high = float(max_positions[name])
        except (KeyError, TypeError, ValueError) as exc:
            raise SGR532TrajectoryError(
                f"trajectory metrics are missing min/max positions for {name}"
            ) from exc
        if not (math.isfinite(low) and math.isfinite(high)):
            raise SGR532TrajectoryError(
                f"trajectory metrics contain non-finite min/max positions for {name}"
            )
        cur_gap = abs(cur - ref)
        limit = max(float(tolerance), cur_gap)
        candidates = (
            (abs(low - ref), "min", low, min_at.get(name)),
            (abs(high - ref), "max", high, max_at.get(name)),
        )
        gap, extreme, value, point = max(candidates, key=lambda item: item[0])
        current_deviation[name] = cur_gap
        allowed_deviation[name] = limit
        max_deviation[name] = gap
        max_deviation_at[name] = {
            "extreme": extreme,
            "position_rad": value,
            "reference_rad": ref,
            **(dict(point) if isinstance(point, Mapping) else {}),
        }
        if cur_gap > float(max_correction_rad) + 1e-9:
            current_over.append(f"{name}={cur_gap:.6f}")
        if gap > limit + 1e-9:
            point = max_deviation_at[name]
            location = ""
            if "point_index" in point:
                location = (
                    f" at point {point['point_index']} t={point.get('time_from_start_s')}s"
                )
            plan_over.append(
                f"{name}={gap:.6f}{location} (current={cur_gap:.6f}, "
                f"allowed={limit:.6f})"
            )

    if current_over:
        raise SGR532TrajectoryError(
            "current non-target joint feedback drift exceeds the closed-loop "
            f"correction limit {float(max_correction_rad):.6f} rad: "
            + ", ".join(sorted(current_over))
        )
    if plan_over:
        raise SGR532TrajectoryError(
            "planned return trajectory moves non-target joints outside the "
            "closed-loop correction envelope "
            f"(tolerance_floor={float(tolerance):.6f}): "
            + ", ".join(sorted(plan_over))
        )
    return {
        "allowed_joint_names": list(allowed),
        "reference_joint_positions": reference,
        "current_joint_positions": current,
        "current_abs_deviation_from_reference_rad": current_deviation,
        "allowed_abs_deviation_rad": allowed_deviation,
        "max_abs_deviation_from_reference_rad": max_deviation,
        "max_abs_deviation_at": max_deviation_at,
        "tolerance_floor_rad": float(tolerance),
        "max_correction_rad": float(max_correction_rad),
    }


class SGR532MotionAPI:
    """Stable Python interface for SGR532 state reading, teaching and motion.

    Required ROS environment (set before importing/constructing):
      ROS_DOMAIN_ID=12
      RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
      ROS_LOCALHOST_ONLY=0

    Public methods:
      get_robot_state, get_joint_positions, get_end_effector_pose,
      save_pose, move_to_saved_pose, move_to_joint_positions,
      gripper_open, gripper_close, stop_motion
    """

    def __init__(
        self,
        *,
        pose_file: Optional[str | Path] = None,
        node_name: str = "sgr532_motion_api",
        action_timeout: float = 10.0,
    ) -> None:
        _check_ros_env()
        self.pose_file = Path(
            pose_file
            or os.environ.get("SGR532_POSE_FILE")
            or DEFAULT_POSE_FILE
        ).expanduser()
        self.action_timeout = float(action_timeout)
        self._closed = False
        self._owns_rclpy = not rclpy.ok()
        if self._owns_rclpy:
            rclpy.init(args=None)

        self._node = Node(node_name)
        self._executor = MultiThreadedExecutor(num_threads=4)
        self._executor.add_node(self._node)
        self._executor_thread = threading.Thread(
            target=self._executor.spin,
            name="sgr532_motion_api_executor",
            daemon=True,
        )
        self._executor_thread.start()

        self._lock = threading.Lock()
        self._state_cv = threading.Condition(self._lock)
        self._motion_lock = threading.Lock()
        self._pose_io_lock = threading.Lock()
        self._latest_state: Optional[Dict[str, float]] = None
        self._latest_state_stamp: Optional[Tuple[int, int]] = None
        self._latest_state_mono = 0.0
        self._cancel_seq = 0
        self._active_goal: Optional[Dict[str, Any]] = None
        self._op_done: Optional[threading.Event] = None

        self._node.create_subscription(
            JointState, "/sgr532/joint_states", self._on_joint_state, 20
        )
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self._node)
        self._move_client = ActionClient(self._node, MoveGroup, "/move_action")
        self._execute_client = ActionClient(
            self._node, ExecuteTrajectory, "/execute_trajectory"
        )
        self._gripper_client = ActionClient(
            self._node,
            FollowJointTrajectory,
            "/sgr532/gripper_controller/follow_joint_trajectory",
        )

    def __enter__(self) -> "SGR532MotionAPI":
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        try:
            self._executor.shutdown()
        except Exception:
            pass
        self._executor_thread.join(timeout=2.0)
        try:
            self._node.destroy_node()
        except Exception:
            pass
        if self._owns_rclpy:
            rclpy.try_shutdown()

    # ------------------------------------------------------------------ state

    def _on_joint_state(self, msg: JointState) -> None:
        positions = {
            str(name): float(position)
            for name, position in zip(msg.name, msg.position)
        }
        if not all(name in positions and math.isfinite(positions[name]) for name in ALL_JOINTS):
            return
        with self._state_cv:
            self._latest_state = positions
            self._latest_state_stamp = (
                int(msg.header.stamp.sec),
                int(msg.header.stamp.nanosec),
            )
            self._latest_state_mono = time.monotonic()
            self._state_cv.notify_all()

    def _fresh_joint_state(self, timeout: float = 5.0, max_age: float = 0.5) -> Dict[str, float]:
        deadline = time.monotonic() + timeout
        with self._state_cv:
            while True:
                now = time.monotonic()
                if (
                    self._latest_state is not None
                    and now - self._latest_state_mono <= max_age
                ):
                    return dict(self._latest_state)
                remaining = deadline - now
                if remaining <= 0:
                    raise SGR532APIError(
                        f"no fresh /sgr532/joint_states received within {timeout:.1f}s"
                    )
                self._state_cv.wait(timeout=min(remaining, 0.1))

    def get_joint_positions(self) -> Dict[str, float]:
        state = self._fresh_joint_state()
        return {name: state[name] for name in ALL_JOINTS}

    def get_end_effector_pose(self, timeout: float = 2.0) -> Dict[str, Any]:
        deadline = time.monotonic() + timeout
        last_error: Optional[Exception] = None
        while time.monotonic() < deadline:
            try:
                transform = self._tf_buffer.lookup_transform(
                    REFERENCE_FRAME,
                    EE_FRAME,
                    rclpy.time.Time(),
                )
                translation = transform.transform.translation
                rotation = transform.transform.rotation
                roll, pitch, yaw = _rpy_from_quaternion(
                    rotation.x, rotation.y, rotation.z, rotation.w
                )
                return {
                    "reference_frame": REFERENCE_FRAME,
                    "child_frame": EE_FRAME,
                    "position_m": {
                        "x": float(translation.x),
                        "y": float(translation.y),
                        "z": float(translation.z),
                    },
                    "orientation_xyzw": {
                        "x": float(rotation.x),
                        "y": float(rotation.y),
                        "z": float(rotation.z),
                        "w": float(rotation.w),
                    },
                    "rpy_rad": [roll, pitch, yaw],
                }
            except (TransformException, SGR532APIError) as exc:
                last_error = exc
                time.sleep(0.05)
        raise SGR532APIError(
            f"TF {REFERENCE_FRAME} -> {EE_FRAME} unavailable within {timeout:.1f}s: {last_error}"
        )

    def get_robot_state(self) -> Dict[str, Any]:
        state = self._fresh_joint_state()
        joints = {name: state[name] for name in ALL_JOINTS}
        arm = {name: joints[name] for name in ARM_JOINTS}
        gripper = {name: joints[name] for name in GRIPPER_JOINTS}
        ee_pose = self.get_end_effector_pose()
        with self._lock:
            stamp = self._latest_state_stamp
        return {
            "robot_model": ROBOT_MODEL,
            "timestamp": utc_now(),
            "joint_state_stamp": (
                None if stamp is None else {"sec": stamp[0], "nanosec": stamp[1]}
            ),
            "reference_frame": REFERENCE_FRAME,
            "ee_frame": EE_FRAME,
            "joint_positions": joints,
            "arm_joint_positions": arm,
            "gripper_joint_positions": gripper,
            "gripper_state": {
                "nominal_state": gripper_nominal_state(gripper["joint_gripper_left"]),
                "left_m": gripper["joint_gripper_left"],
                "right_m": gripper["joint_gripper_right"],
                "effective_range_m": list(GRIPPER_EFFECTIVE_RANGE_M),
                "urdf_range_m": list(URDF_GRIPPER_LIMITS_M),
                "model_full_opening_m": GRIPPER_MODEL_FULL_OPENING_M,
            },
            "end_effector_pose": ee_pose,
        }

    def _wait_arm_stable(
        self,
        *,
        target: Optional[Dict[str, float]] = None,
        target_tolerance: float = ARM_END_TOL_RAD,
        timeout: float = ARM_SETTLE_TIMEOUT_S,
        window: float = ARM_STABLE_WINDOW_S,
        drift_tolerance: float = ARM_STABLE_TOL_RAD,
    ) -> Tuple[Dict[str, float], float]:
        """Wait for a quiet window of arm motion and optional target arrival."""
        deadline = time.monotonic() + timeout
        base_full = self.get_joint_positions()
        base_arm = validate_arm_joint_positions(
            {name: base_full[name] for name in ARM_JOINTS}
        )
        base_at = time.monotonic()
        last_drift = 0.0
        last_target_error = 0.0
        while True:
            time.sleep(STATE_POLL_S)
            now_full = self.get_joint_positions()
            now_arm = validate_arm_joint_positions(
                {name: now_full[name] for name in ARM_JOINTS}
            )
            if time.monotonic() - base_at >= window:
                last_drift = max(
                    abs(now_arm[name] - base_arm[name]) for name in ARM_JOINTS
                )
                last_target_error = (
                    max(abs(now_arm[name] - target[name]) for name in ARM_JOINTS)
                    if target is not None
                    else 0.0
                )
                if (
                    last_drift <= drift_tolerance
                    and (target is None or last_target_error <= target_tolerance)
                ):
                    return now_arm, last_drift
                base_arm = now_arm
                base_at = time.monotonic()
            if time.monotonic() >= deadline:
                raise SGR532APIError(
                    f"arm did not settle within {timeout:.1f}s "
                    f"(window drift={last_drift:.4f} rad, "
                    f"target error={last_target_error:.4f} rad)"
                )

    # ----------------------------------------------------------------- poses

    def _empty_pose_doc(self) -> Dict[str, Any]:
        return {
            "schema_version": POSE_SCHEMA_VERSION,
            "robot_model": ROBOT_MODEL,
            "reference_frame": REFERENCE_FRAME,
            "poses": {},
        }

    def _read_pose_doc(self) -> Dict[str, Any]:
        path = self.pose_file
        if not path.exists():
            return self._empty_pose_doc()
        try:
            with path.open("r", encoding="utf-8") as handle:
                doc = json.load(handle)
        except (OSError, json.JSONDecodeError) as exc:
            raise SGR532PoseError(f"cannot read pose file {path}: {exc}") from exc
        if not isinstance(doc, dict) or not isinstance(doc.get("poses"), dict):
            raise SGR532PoseError(f"pose file {path} has invalid schema")
        return doc

    def _write_pose_doc(self, doc: Dict[str, Any]) -> None:
        path = self.pose_file
        try:
            path.parent.mkdir(parents=True, exist_ok=True)
            fd, tmp_name = tempfile.mkstemp(
                prefix=path.name + ".",
                suffix=".tmp",
                dir=str(path.parent),
            )
            try:
                with os.fdopen(fd, "w", encoding="utf-8") as handle:
                    json.dump(doc, handle, ensure_ascii=False, indent=2, sort_keys=True)
                    handle.write("\n")
                    handle.flush()
                    os.fsync(handle.fileno())
                os.chmod(tmp_name, 0o644)
                os.replace(tmp_name, path)
            except Exception:
                try:
                    os.unlink(tmp_name)
                except OSError:
                    pass
                raise
        except OSError as exc:
            raise SGR532PoseError(f"cannot write pose file {path}: {exc}") from exc

    def _get_pose_entry(self, name: str) -> Dict[str, Any]:
        cleaned = validate_pose_name(name)
        with self._pose_io_lock:
            doc = self._read_pose_doc()
        entry = doc["poses"].get(cleaned)
        if not isinstance(entry, dict):
            raise SGR532PoseError(f"saved pose not found: {cleaned}")
        return entry

    def save_pose(self, name: str, *, overwrite: bool = False) -> Dict[str, Any]:
        cleaned = validate_pose_name(name)
        if self._motion_lock.locked():
            raise SGR532PoseError("refusing to save pose while a motion is in progress")
        try:
            settled_arm, _ = self._wait_arm_stable()
        except SGR532APIError as exc:
            raise SGR532PoseError(str(exc)) from exc
        state = self.get_robot_state()
        arm = validate_arm_joint_positions(state["arm_joint_positions"])
        capture_drift = max(
            abs(arm[joint] - settled_arm[joint]) for joint in ARM_JOINTS
        )
        if capture_drift > ARM_STABLE_TOL_RAD:
            raise SGR532PoseError(
                f"robot moved while capturing pose (drift {capture_drift:.4f} rad)"
            )
        left = _finite(
            state["gripper_joint_positions"]["joint_gripper_left"],
            "joint_gripper_left",
        )
        right = _finite(
            state["gripper_joint_positions"]["joint_gripper_right"],
            "joint_gripper_right",
        )
        for label, value in (("left", left), ("right", right)):
            lo, hi = URDF_GRIPPER_LIMITS_M
            if value < lo - 1e-6 or value > hi + 1e-6:
                raise SGR532PoseError(
                    f"gripper {label} position {value:.6f} outside URDF limits [{lo}, {hi}]"
                )
        ee_pose = state["end_effector_pose"]
        created_at = utc_now()
        entry = {
            "name": cleaned,
            "robot_model": ROBOT_MODEL,
            "reference_frame": REFERENCE_FRAME,
            "created_at": created_at,
            "joint_names": list(ARM_JOINTS),
            "joint_positions_rad": [arm[joint] for joint in ARM_JOINTS],
            "joint_positions": arm,
            "end_effector_pose": ee_pose,
            "gripper": {
                "joint_names": list(GRIPPER_JOINTS),
                "positions_m": {
                    "joint_gripper_left": float(left),
                    "joint_gripper_right": float(right),
                },
                "nominal_state": gripper_nominal_state(left),
            },
        }
        with self._pose_io_lock:
            doc = self._read_pose_doc()
            existing = doc["poses"].get(cleaned)
            if existing is not None and not overwrite:
                raise SGR532PoseError(
                    f"pose '{cleaned}' already exists; pass overwrite=True to replace"
                )
            doc["poses"][cleaned] = entry
            doc["updated_at"] = created_at
            doc["schema_version"] = POSE_SCHEMA_VERSION
            doc["robot_model"] = ROBOT_MODEL
            doc["reference_frame"] = REFERENCE_FRAME
            self._write_pose_doc(doc)
        return entry

    # -------------------------------------------------------------- motion IO

    def _is_cancelled(self, op_seq: int) -> bool:
        with self._lock:
            return self._cancel_seq != op_seq

    def _begin_motion(self) -> Tuple[int, threading.Event]:
        if not self._motion_lock.acquire(blocking=False):
            raise SGR532APIError("another motion operation is already in progress")
        with self._lock:
            op_seq = self._cancel_seq
            op_done = threading.Event()
            self._op_done = op_done
        return op_seq, op_done

    def _finish_motion(self, op_done: threading.Event) -> None:
        with self._lock:
            if self._op_done is op_done:
                self._op_done = None
            self._active_goal = None
        op_done.set()
        try:
            self._motion_lock.release()
        except RuntimeError:
            pass

    def _wait_server(self, client: ActionClient, timeout: float = 5.0) -> bool:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if client.server_is_ready():
                return True
            time.sleep(0.05)
        return False

    @staticmethod
    def _wait_future(future: Any, timeout: float) -> bool:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if future.done():
                return True
            time.sleep(0.02)
        return future.done()

    def _cancel_goal(self, goal_handle: Any) -> bool:
        try:
            goal_handle.cancel_goal_async()
            return True
        except Exception:
            return False

    def _wait_result(
        self,
        goal_handle: Any,
        result_future: Any,
        timeout: float,
    ) -> Tuple[Any, bool, bool]:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if result_future.done():
                try:
                    return result_future.result(), False, False
                except Exception:
                    return None, False, False
            time.sleep(0.02)
        cancel_ok = self._cancel_goal(goal_handle)
        grace = time.monotonic() + 2.0
        while time.monotonic() < grace:
            if result_future.done():
                try:
                    return result_future.result(), True, cancel_ok
                except Exception:
                    return None, True, cancel_ok
            time.sleep(0.02)
        return None, True, cancel_ok

    def _send_goal(
        self,
        client: ActionClient,
        goal: Any,
        kind: str,
        op_seq: int,
        timeout: float,
    ) -> Dict[str, Any]:
        if self._is_cancelled(op_seq):
            return {
                "accepted": False,
                "result": None,
                "timed_out": False,
                "cancelled": True,
                "cancel_requested": True,
                "error": f"{kind} cancelled before goal send",
            }
        if not self._wait_server(client, timeout=5.0):
            return {
                "accepted": False,
                "result": None,
                "timed_out": False,
                "cancelled": self._is_cancelled(op_seq),
                "cancel_requested": False,
                "error": f"{kind} action server not ready",
            }
        try:
            send_future = client.send_goal_async(goal)
        except Exception as exc:
            return {
                "accepted": False,
                "result": None,
                "timed_out": False,
                "cancelled": self._is_cancelled(op_seq),
                "cancel_requested": False,
                "error": f"send_goal_async failed: {exc}",
            }
        if not self._wait_future(send_future, 10.0):
            return {
                "accepted": False,
                "result": None,
                "timed_out": True,
                "cancelled": self._is_cancelled(op_seq),
                "cancel_requested": False,
                "error": "goal acceptance timed out",
            }
        try:
            goal_handle = send_future.result()
        except Exception as exc:
            return {
                "accepted": False,
                "result": None,
                "timed_out": False,
                "cancelled": self._is_cancelled(op_seq),
                "cancel_requested": False,
                "error": f"goal response failed: {exc}",
            }
        if goal_handle is None or not goal_handle.accepted:
            return {
                "accepted": False,
                "result": None,
                "timed_out": False,
                "cancelled": self._is_cancelled(op_seq),
                "cancel_requested": False,
                "error": f"{kind} goal rejected",
            }
        with self._lock:
            self._active_goal = {
                "kind": kind,
                "goal_handle": goal_handle,
            }
        cancelled_before = self._is_cancelled(op_seq)
        cancel_before_ok = self._cancel_goal(goal_handle) if cancelled_before else False
        try:
            result_future = goal_handle.get_result_async()
        except Exception as exc:
            with self._lock:
                self._active_goal = None
            return {
                "accepted": True,
                "result": None,
                "timed_out": False,
                "cancelled": cancelled_before or self._is_cancelled(op_seq),
                "cancel_requested": cancel_before_ok,
                "error": f"get_result_async failed: {exc}",
            }
        result, timed_out, timeout_cancel_ok = self._wait_result(
            goal_handle, result_future, timeout
        )
        with self._lock:
            if self._active_goal is not None and self._active_goal.get("goal_handle") is goal_handle:
                self._active_goal = None
        cancelled = cancelled_before or self._is_cancelled(op_seq)
        error = None
        if timed_out:
            error = f"{kind} result timed out after {timeout:.1f}s; cancellation requested"
        elif result is None:
            error = f"{kind} result unavailable"
        return {
            "accepted": True,
            "result": result,
            "timed_out": timed_out,
            "cancelled": cancelled,
            "cancel_requested": bool(timeout_cancel_ok or cancel_before_ok or (timed_out or cancelled)),
            "error": error,
        }

    def _state_for_result(self) -> Dict[str, Any]:
        try:
            joints = self.get_joint_positions()
            return {
                "joint_positions": joints,
                "arm_joint_positions": {n: joints[n] for n in ARM_JOINTS},
                "gripper_joint_positions": {n: joints[n] for n in GRIPPER_JOINTS},
            }
        except Exception as exc:
            return {"state_error": str(exc)}

    def _make_move_goal(self, target: Dict[str, float], plan_only: bool) -> MoveGroup.Goal:
        goal = MoveGroup.Goal()
        request = goal.request
        request.group_name = "sagittarius_arm"
        request.num_planning_attempts = ARM_PLANNING_ATTEMPTS
        request.allowed_planning_time = ARM_PLANNING_TIME_S
        request.max_velocity_scaling_factor = MAX_ARM_VELOCITY_SCALING
        request.max_acceleration_scaling_factor = MAX_ARM_ACCELERATION_SCALING
        constraints = Constraints()
        for name in ARM_JOINTS:
            jc = JointConstraint()
            jc.joint_name = name
            jc.position = float(target[name])
            jc.tolerance_above = ARM_GOAL_TOLERANCE_RAD
            jc.tolerance_below = ARM_GOAL_TOLERANCE_RAD
            jc.weight = 1.0
            constraints.joint_constraints.append(jc)
        request.goal_constraints.append(constraints)
        goal.planning_options.plan_only = bool(plan_only)
        goal.planning_options.replan = False
        goal.planning_options.replan_attempts = 0
        return goal

    def _execute_arm_target(
        self,
        target: Dict[str, float],
        *,
        result: Dict[str, Any],
        timeout: Optional[float] = None,
        allowed_joint_names: Optional[Tuple[str, ...]] = None,
        joint_scope_reference: Optional[Mapping[str, Any]] = None,
    ) -> Dict[str, Any]:
        """Plan, validate and execute an already-reviewed arm target.

        ``allowed_joint_names`` restricts which joints may move.  When set,
        the enforced scope is checked against the planned trajectory before
        execution; a plan that moves any other joint beyond
        ``ARM_GOAL_TOLERANCE_RAD`` is rejected without sending it to the
        controller.

        ``joint_scope_reference`` optionally names the original pose for a
        closed-loop return leg.  Non-target joints may then correct only the
        drift that already exists in the measured start state relative to that
        reference; the plan may not increase that drift.  This mode is meant
        for returning a position after feedback tracking error and never
        relaxes the six-joint hard limits.
        """

        allowed: Optional[Tuple[str, ...]] = None
        if allowed_joint_names is not None:
            allowed = tuple(dict.fromkeys(str(name) for name in allowed_joint_names))
            if not allowed or any(name not in ARM_JOINTS for name in allowed):
                raise SGR532APIError(
                    f"allowed_joint_names must be a non-empty subset of {list(ARM_JOINTS)}"
                )
            result["allowed_joint_names"] = list(allowed)
        scope_reference: Optional[Dict[str, float]] = None
        if joint_scope_reference is not None:
            if allowed is None:
                raise SGR532APIError(
                    "joint_scope_reference requires allowed_joint_names"
                )
            scope_reference = validate_arm_joint_positions(joint_scope_reference)
            result["joint_scope_reference"] = dict(scope_reference)
        op_seq, op_done = self._begin_motion()
        try:
            start_full = self.get_joint_positions()
            start = validate_arm_joint_positions(
                {n: start_full[n] for n in ARM_JOINTS}
            )
            result["start_joint_positions"] = start
            already_there = all(
                abs(start[n] - target[n]) <= 1e-4 for n in ARM_JOINTS
            )
            if already_there:
                result.update(
                    ok=True,
                    already_at_target=True,
                    actual_joint_positions=start,
                )
                return result

            plan_timeout = timeout if timeout is not None else 30.0
            plan_goal = self._make_move_goal(target, plan_only=True)
            plan_out = self._send_goal(
                self._move_client, plan_goal, "plan_only", op_seq, plan_timeout
            )
            result["plan_action"] = {
                "accepted": plan_out["accepted"],
                "timed_out": plan_out["timed_out"],
                "cancelled": plan_out["cancelled"],
                "cancel_requested": plan_out["cancel_requested"],
            }
            if not plan_out["accepted"] or plan_out["result"] is None:
                result.update(
                    error=plan_out["error"] or "plan failed",
                    stage="plan",
                    timed_out=plan_out["timed_out"],
                    cancelled=plan_out["cancelled"],
                    cancel_requested=plan_out["cancel_requested"],
                    actual_state=self._state_for_result(),
                )
                return result
            plan_wrapped = plan_out["result"]
            plan_result = plan_wrapped.result
            plan_error = int(plan_result.error_code.val)
            result["plan_action"].update(
                status=int(plan_wrapped.status),
                error_code=plan_error,
            )
            if plan_out["cancelled"] or plan_out["timed_out"]:
                result.update(
                    error="planning cancelled"
                    if plan_out["cancelled"]
                    else "planning timed out",
                    stage="plan",
                    timed_out=plan_out["timed_out"],
                    cancelled=plan_out["cancelled"],
                    cancel_requested=plan_out["cancel_requested"],
                    actual_state=self._state_for_result(),
                )
                return result
            if plan_wrapped.status != GoalStatus.STATUS_SUCCEEDED or plan_error != 1:
                result.update(
                    error=f"plan_only failed status={plan_wrapped.status} error_code={plan_error}",
                    stage="plan",
                    actual_state=self._state_for_result(),
                )
                return result
            planned = plan_result.planned_trajectory
            try:
                metrics = validate_trajectory(planned, start, target)
            except SGR532TrajectoryError as exc:
                result.update(
                    error=f"trajectory validation failed: {exc}",
                    stage="validate",
                    actual_state=self._state_for_result(),
                )
                return result
            result["planned_trajectory"] = metrics
            if allowed is not None:
                scope_info: Dict[str, Any] = {
                    "allowed_joint_names": list(allowed),
                    "mode": "start",
                    "tolerance_rad": float(ARM_GOAL_TOLERANCE_RAD),
                }
                if scope_reference is not None:
                    scope_info.update(
                        mode="closed_loop_reference",
                        reference_joint_positions=dict(scope_reference),
                        current_joint_positions={
                            name: float(start[name]) for name in ARM_JOINTS
                        },
                    )
                result["allowed_joint_scope"] = scope_info
                try:
                    if scope_reference is None:
                        disallowed_drift = validate_allowed_joint_motion(metrics, allowed)
                    else:
                        correction = validate_closed_loop_joint_motion(
                            metrics,
                            allowed,
                            reference_joint_positions=scope_reference,
                            current_joint_positions=start,
                        )
                        result["closed_loop_joint_correction"] = correction
                        disallowed_drift = {
                            name: float(
                                metrics["max_abs_delta_from_start_rad"].get(name, 0.0)
                            )
                            for name in ARM_JOINTS
                            if name not in allowed
                        }
                except SGR532TrajectoryError as exc:
                    result.update(
                        error=f"trajectory joint-scope validation failed: {exc}",
                        stage="validate",
                        actual_state=self._state_for_result(),
                    )
                    return result
                result["disallowed_joint_max_delta_from_start_rad"] = disallowed_drift
            if self._is_cancelled(op_seq):
                result.update(
                    error="stop_motion requested before execution",
                    stage="validate",
                    cancelled=True,
                    cancel_requested=True,
                    actual_state=self._state_for_result(),
                )
                return result

            duration = float(metrics["duration_s"])
            exec_timeout = (
                float(timeout)
                if timeout is not None
                else max(10.0, duration + 8.0)
            )
            exec_goal = ExecuteTrajectory.Goal()
            exec_goal.trajectory = planned
            exec_out = self._send_goal(
                self._execute_client, exec_goal, "execute_trajectory", op_seq, exec_timeout
            )
            exec_meta: Dict[str, Any] = {
                "accepted": exec_out["accepted"],
                "timed_out": exec_out["timed_out"],
                "cancelled": exec_out["cancelled"],
                "cancel_requested": exec_out["cancel_requested"],
                "timeout_s": exec_timeout,
            }
            if exec_out["result"] is not None:
                exec_meta["status"] = int(exec_out["result"].status)
                exec_meta["error_code"] = int(exec_out["result"].result.error_code.val)
            result["execution"] = exec_meta
            if exec_out["cancelled"] or exec_out["timed_out"] or exec_out["result"] is None:
                result.update(
                    error=exec_out["error"] or "execution did not complete",
                    stage="execute",
                    timed_out=exec_out["timed_out"],
                    cancelled=exec_out["cancelled"],
                    cancel_requested=exec_out["cancel_requested"],
                    actual_state=self._state_for_result(),
                )
                return result
            wrapped = exec_out["result"]
            exec_error = int(wrapped.result.error_code.val)
            if wrapped.status != GoalStatus.STATUS_SUCCEEDED or exec_error != 1:
                result.update(
                    error=f"execute_trajectory failed status={wrapped.status} error_code={exec_error}",
                    stage="execute",
                    actual_state=self._state_for_result(),
                )
                return result
            # Require a quiet window and actual arrival before reporting success.
            try:
                settled_arm, settle_drift = self._wait_arm_stable(
                    target=target,
                    target_tolerance=ARM_END_TOL_RAD,
                    timeout=ARM_SETTLE_TIMEOUT_S,
                )
            except SGR532APIError as exc:
                result.update(
                    error=str(exc),
                    stage="execute",
                    actual_state=self._state_for_result(),
                )
                return result
            actual = self.get_joint_positions()
            actual_arm = {n: actual[n] for n in ARM_JOINTS}
            result["actual_joint_positions"] = actual_arm
            result["settle_window_drift_rad"] = settle_drift
            result["actual_gripper_positions"] = {
                n: actual[n] for n in GRIPPER_JOINTS
            }
            if not all(
                abs(actual_arm[n] - target[n]) <= ARM_END_TOL_RAD
                for n in ARM_JOINTS
            ):
                result.update(
                    error="final actual joint positions do not match target within tolerance",
                    stage="execute",
                )
                return result
            final_drift = max(
                abs(actual_arm[n] - settled_arm[n]) for n in ARM_JOINTS
            )
            if final_drift > ARM_STABLE_TOL_RAD:
                result.update(
                    error=f"arm moved during final readback (drift {final_drift:.4f} rad)",
                    stage="execute",
                    actual_state=self._state_for_result(),
                )
                return result
            result["ok"] = True
            return result
        finally:
            self._finish_motion(op_done)

    def move_to_saved_pose(
        self,
        name: str,
        *,
        timeout: Optional[float] = None,
    ) -> Dict[str, Any]:
        entry = self._get_pose_entry(name)
        target = validate_arm_joint_positions(entry.get("joint_positions", {}))
        return self._execute_arm_target(
            target,
            result={
                "ok": False,
                "action": "move_to_saved_pose",
                "pose": entry.get("name", name),
                "target_joint_positions": target,
            },
            timeout=timeout,
        )

    def move_to_joint_positions(
        self,
        target_joint_positions: Dict[str, Any],
        *,
        allowed_joint_names: Optional[Tuple[str, ...]] = None,
        joint_scope_reference: Optional[Mapping[str, Any]] = None,
        timeout: Optional[float] = None,
    ) -> Dict[str, Any]:
        """Move to an explicit six-joint target with optional joint scope.

        This method is for narrow reviewed skills (for example a wrist-only
        test).  Callers must pass a complete six-joint target; unknown,
        missing or out-of-limit values are rejected before any goal is sent.
        ``joint_scope_reference`` enables a bounded closed-loop return
        correction; see ``_execute_arm_target``.
        """

        target = validate_arm_joint_positions(target_joint_positions)
        return self._execute_arm_target(
            target,
            result={
                "ok": False,
                "action": "move_to_joint_positions",
                "target_joint_positions": target,
            },
            timeout=timeout,
            allowed_joint_names=allowed_joint_names,
            joint_scope_reference=joint_scope_reference,
        )

    # -------------------------------------------------------------- gripper

    def _set_gripper(
        self,
        target_m: float,
        label: str,
        *,
        timeout: Optional[float] = None,
    ) -> Dict[str, Any]:
        target = validate_gripper_target(target_m)
        op_seq, op_done = self._begin_motion()
        result: Dict[str, Any] = {
            "ok": False,
            "action": label,
            "target_m": target,
        }
        try:
            current = self.get_joint_positions()
            current_left = _finite(
                current["joint_gripper_left"], "joint_gripper_left"
            )
            if (
                current_left < URDF_GRIPPER_LIMITS_M[0] - 1e-6
                or current_left > URDF_GRIPPER_LIMITS_M[1] + 1e-6
            ):
                raise SGR532APIError(
                    f"current joint_gripper_left={current_left:.6f} m is outside "
                    f"URDF limits {URDF_GRIPPER_LIMITS_M}"
                )
            if abs(current_left - target) <= 1e-5:
                result.update(
                    ok=True,
                    already_at_target=True,
                    actual_left_m=current_left,
                    actual_right_m=float(current["joint_gripper_right"]),
                )
                return result
            goal = FollowJointTrajectory.Goal()
            goal.trajectory.joint_names = ["joint_gripper_left"]
            target_pt = JointTrajectoryPoint()
            target_pt.positions = [float(target)]
            target_pt.time_from_start = Duration(
                sec=int(GRIPPER_MOVE_DURATION_S),
                nanosec=int((GRIPPER_MOVE_DURATION_S % 1.0) * 1e9),
            )
            goal.trajectory.points = [target_pt]
            goal_timeout = timeout if timeout is not None else max(
                self.action_timeout, GRIPPER_MOVE_DURATION_S + 5.0
            )
            out = self._send_goal(
                self._gripper_client, goal, label, op_seq, goal_timeout
            )
            result["action_result"] = {
                "accepted": out["accepted"],
                "timed_out": out["timed_out"],
                "cancelled": out["cancelled"],
                "cancel_requested": out["cancel_requested"],
            }
            if out["result"] is not None:
                result["action_result"]["status"] = int(out["result"].status)
                result["action_result"]["error_code"] = int(
                    out["result"].result.error_code
                )
            if out["cancelled"] or out["timed_out"] or out["result"] is None:
                result.update(
                    error=out["error"] or "gripper action did not complete",
                    timed_out=out["timed_out"],
                    cancelled=out["cancelled"],
                    cancel_requested=out["cancel_requested"],
                    actual_state=self._state_for_result(),
                )
                return result
            wrapped = out["result"]
            if wrapped.status != GoalStatus.STATUS_SUCCEEDED or int(wrapped.result.error_code) != 0:
                result.update(
                    error=f"gripper controller failed status={wrapped.status} "
                    f"error_code={int(wrapped.result.error_code)}",
                    timed_out=out["timed_out"],
                    cancelled=out["cancelled"],
                    cancel_requested=out["cancel_requested"],
                    actual_state=self._state_for_result(),
                )
                return result
            deadline = time.monotonic() + 3.0
            actual = self.get_joint_positions()
            while time.monotonic() < deadline:
                if abs(actual["joint_gripper_left"] - target) <= GRIPPER_RESULT_TOL_M:
                    break
                time.sleep(0.05)
                actual = self.get_joint_positions()
            left = float(actual["joint_gripper_left"])
            right = float(actual["joint_gripper_right"])
            result.update(
                actual_left_m=left,
                actual_right_m=right,
                nominal_state=gripper_nominal_state(left),
            )
            if abs(left - target) > GRIPPER_RESULT_TOL_M:
                result.update(
                    error=f"gripper actual left={left:.6f} differs from target "
                    f"{target:.6f} by more than {GRIPPER_RESULT_TOL_M} m"
                )
                return result
            if abs(right - left) > 0.002:
                result["feedback_warning"] = (
                    f"right/left feedback differ by {abs(right - left):.6f} m"
                )
            result["ok"] = True
            return result
        finally:
            self._finish_motion(op_done)

    def gripper_open(self, *, timeout: Optional[float] = None) -> Dict[str, Any]:
        return self._set_gripper(
            GRIPPER_OPEN_POSITION_M, "gripper_open", timeout=timeout
        )

    def gripper_close(self, *, timeout: Optional[float] = None) -> Dict[str, Any]:
        return self._set_gripper(
            GRIPPER_CLOSE_POSITION_M, "gripper_close", timeout=timeout
        )

    # ---------------------------------------------------------------- stop

    def stop_motion(self) -> Dict[str, Any]:
        with self._lock:
            self._cancel_seq += 1
            active = dict(self._active_goal) if self._active_goal else None
            op_done = self._op_done
        cancel_requested = False
        if active is not None:
            cancel_requested = self._cancel_goal(active["goal_handle"])
        if op_done is not None:
            op_done.wait(timeout=3.0)
        with self._lock:
            still_active = self._active_goal is not None
        snapshot = self._state_for_result()
        return {
            "ok": True,
            "action": "stop_motion",
            "cancel_requested": bool(cancel_requested),
            "active_action": None if active is None else active["kind"],
            "still_active": bool(still_active),
            "actual_state": snapshot,
            "note": "software cancel only; use the independent hardware emergency stop for physical safety",
        }
