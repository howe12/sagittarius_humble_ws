#!/usr/bin/env python3
"""Offline unit tests for SGR532MotionAPI pure validation helpers.

These tests do not initialize ROS or send any robot command.
"""

from __future__ import annotations

import math
import unittest
from types import SimpleNamespace

from builtin_interfaces.msg import Duration
from moveit_msgs.msg import RobotTrajectory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from sgr532_motion_api import (
    ARM_JOINTS,
    GRIPPER_CLOSE_POSITION_M,
    GRIPPER_EFFECTIVE_RANGE_M,
    GRIPPER_MODEL_FULL_OPENING_M,
    GRIPPER_SDK_EFFECTIVE_MIN_M,
    SGR532MotionAPI,
    SGR532APIError,
    SGR532PoseError,
    SGR532TrajectoryError,
    _rpy_from_quaternion,
    gripper_nominal_state,
    gripper_position_to_raw,
    gripper_raw_to_position,
    validate_allowed_joint_motion,
    validate_closed_loop_joint_motion,
    validate_arm_joint_positions,
    validate_gripper_target,
    validate_pose_name,
    validate_trajectory,
)


def make_point(positions, seconds):
    return SimpleNamespace(
        positions=list(positions),
        time_from_start=SimpleNamespace(sec=seconds, nanosec=0),
    )


def make_trajectory(names, rows, times):
    return SimpleNamespace(
        joint_trajectory=SimpleNamespace(
            joint_names=list(names),
            points=[make_point(row, sec) for row, sec in zip(rows, times)],
        )
    )


def make_robot_trajectory(names, rows, times):
    jt = JointTrajectory()
    jt.joint_names = list(names)
    for row, seconds in zip(rows, times):
        point = JointTrajectoryPoint()
        point.positions = [float(value) for value in row]
        whole = int(seconds)
        point.time_from_start = Duration(
            sec=whole, nanosec=int(round((seconds - whole) * 1e9))
        )
        jt.points.append(point)
    trajectory = RobotTrajectory()
    trajectory.joint_trajectory = jt
    return trajectory


class TrajectoryValidationTest(unittest.TestCase):
    def setUp(self):
        self.start = {name: 0.0 for name in ARM_JOINTS}
        self.target = dict(self.start)
        self.target["joint6"] = -0.10
        self.rows = [
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0, 0.0, 0.0, -0.05],
            [0.0, 0.0, 0.0, 0.0, 0.0, -0.10],
        ]
        self.times = [0, 1, 2]

    def test_valid_full_six_joint_trajectory(self):
        traj = make_trajectory(ARM_JOINTS, self.rows, self.times)
        metrics = validate_trajectory(traj, self.start, self.target)
        self.assertEqual(metrics["point_count"], 3)
        self.assertEqual(metrics["duration_s"], 2.0)
        self.assertAlmostEqual(metrics["max_abs_delta_from_start_rad"]["joint6"], 0.10)
        self.assertAlmostEqual(metrics["max_abs_step_rad"]["joint6"], 0.05)

    def test_reordered_joint_names_are_mapped_by_name(self):
        names = list(reversed(ARM_JOINTS))
        rows = [list(reversed(row)) for row in self.rows]
        traj = make_trajectory(names, rows, self.times)
        metrics = validate_trajectory(traj, self.start, self.target)
        self.assertAlmostEqual(metrics["end_joint_positions"]["joint6"], -0.10)

    def test_single_joint_only_trajectory_rejected(self):
        traj = SimpleNamespace(
            joint_trajectory=SimpleNamespace(
                joint_names=["joint6"],
                points=[
                    make_point([0.0], 0),
                    make_point([-0.10], 2),
                ],
            )
        )
        with self.assertRaises(SGR532TrajectoryError):
            validate_trajectory(traj, self.start, self.target)

    def test_missing_joint_rejected(self):
        traj = make_trajectory(ARM_JOINTS[:-1], [row[:-1] for row in self.rows], self.times)
        with self.assertRaises(SGR532TrajectoryError):
            validate_trajectory(traj, self.start, self.target)

    def test_out_of_limit_rejected(self):
        self.target["joint5"] = -1.60
        self.rows[1][4] = -1.81
        self.rows[2][4] = -1.60
        traj = make_trajectory(ARM_JOINTS, self.rows, self.times)
        with self.assertRaises(SGR532TrajectoryError):
            validate_trajectory(traj, self.start, self.target)

    def test_non_finite_position_rejected(self):
        self.rows[1][5] = math.nan
        traj = make_trajectory(ARM_JOINTS, self.rows, self.times)
        with self.assertRaises(SGR532APIError):
            validate_trajectory(traj, self.start, self.target)

    def test_start_mismatch_rejected(self):
        self.rows[0][1] = 0.1
        traj = make_trajectory(ARM_JOINTS, self.rows, self.times)
        with self.assertRaises(SGR532TrajectoryError):
            validate_trajectory(traj, self.start, self.target)

    def test_end_mismatch_rejected(self):
        self.rows[-1][5] = -0.13
        traj = make_trajectory(ARM_JOINTS, self.rows, self.times)
        with self.assertRaises(SGR532TrajectoryError):
            validate_trajectory(traj, self.start, self.target)

    def test_non_monotonic_time_rejected(self):
        traj = make_trajectory(ARM_JOINTS, self.rows, [0, 2, 2])
        with self.assertRaises(SGR532TrajectoryError):
            validate_trajectory(traj, self.start, self.target)

    def test_single_point_rejected(self):
        traj = make_trajectory(ARM_JOINTS, self.rows[:1], [0])
        with self.assertRaises(SGR532TrajectoryError):
            validate_trajectory(traj, self.start, self.target)

    def test_allowed_joint_scope_accepts_wrist_only_plan(self):
        traj = make_trajectory(ARM_JOINTS, self.rows, self.times)
        metrics = validate_trajectory(traj, self.start, self.target)
        drift = validate_allowed_joint_motion(metrics, ("joint6",))
        self.assertNotIn("joint6", drift)
        self.assertEqual(set(drift), set(ARM_JOINTS) - {"joint6"})
        for value in drift.values():
            self.assertAlmostEqual(value, 0.0)

    def test_allowed_joint_scope_rejects_other_joint_motion(self):
        rows = [list(row) for row in self.rows]
        rows[-1][4] = 0.02
        target = dict(self.start)
        target["joint6"] = -0.10
        target["joint5"] = 0.02
        traj = make_trajectory(ARM_JOINTS, rows, self.times)
        metrics = validate_trajectory(traj, self.start, target)
        with self.assertRaises(SGR532TrajectoryError):
            validate_allowed_joint_motion(metrics, ("joint6",))

    def test_bad_position_length_rejected(self):
        self.rows[1] = self.rows[1][:-1]
        traj = make_trajectory(ARM_JOINTS, self.rows, self.times)
        with self.assertRaises(SGR532TrajectoryError):
            validate_trajectory(traj, self.start, self.target)


class ClosedLoopJointScopeTest(unittest.TestCase):
    def setUp(self):
        self.reference = {name: 0.0 for name in ARM_JOINTS}
        self.current = dict(self.reference)
        self.current["joint3"] = 0.021889
        self.current["joint6"] = 0.10
        self.target = dict(self.reference)
        self.rows = [
            [0.0, 0.0, 0.021889, 0.0, 0.0, 0.10],
            [0.0, 0.0, 0.016000, 0.0, 0.0, 0.075],
            [0.0, 0.0, 0.008000, 0.0, 0.0, 0.04],
            [0.0, 0.0, 0.000000, 0.0, 0.0, 0.0],
        ]
        self.times = [0.0, 1.0, 2.0, 3.0]

    def metrics(self, rows=None):
        traj = make_trajectory(ARM_JOINTS, rows or self.rows, self.times)
        return validate_trajectory(traj, self.current, self.target)

    def test_trajectory_metrics_record_extrema_and_worst_point(self):
        metrics = self.metrics()
        self.assertEqual(metrics["min_joint_positions"]["joint3"], 0.0)
        self.assertEqual(metrics["max_joint_positions"]["joint3"], 0.021889)
        self.assertEqual(
            metrics["max_abs_delta_from_start_at"]["joint3"]["point_index"], 3
        )
        self.assertAlmostEqual(
            metrics["max_abs_delta_from_start_at"]["joint3"]["position_rad"],
            0.0,
        )
        self.assertEqual(
            metrics["max_joint_positions_at"]["joint6"]["point_index"], 0
        )
        self.assertEqual(
            metrics["min_joint_positions_at"]["joint6"]["point_index"], 3
        )

    def test_legacy_scope_guard_reproduces_j3_failure_on_return(self):
        metrics = self.metrics()
        with self.assertRaises(SGR532TrajectoryError) as caught:
            validate_allowed_joint_motion(metrics, ("joint6",))
        self.assertIn("joint3=0.021889", str(caught.exception))

    def test_return_can_correct_existing_tracking_drift(self):
        metrics = self.metrics()
        result = validate_closed_loop_joint_motion(
            metrics,
            ("joint6",),
            reference_joint_positions=self.reference,
            current_joint_positions=self.current,
        )
        self.assertAlmostEqual(
            result["current_abs_deviation_from_reference_rad"]["joint3"], 0.021889
        )
        self.assertAlmostEqual(
            result["max_abs_deviation_from_reference_rad"]["joint3"], 0.021889
        )
        self.assertAlmostEqual(
            result["allowed_abs_deviation_rad"]["joint3"], 0.021889
        )
        self.assertEqual(
            result["max_abs_deviation_at"]["joint3"]["point_index"], 0
        )
        self.assertNotIn("joint6", result["max_abs_deviation_from_reference_rad"])

    def test_return_cannot_increase_existing_drift(self):
        rows = [list(row) for row in self.rows]
        rows[1][2] = 0.030000
        metrics = self.metrics(rows)
        with self.assertRaises(SGR532TrajectoryError) as caught:
            validate_closed_loop_joint_motion(
                metrics,
                ("joint6",),
                reference_joint_positions=self.reference,
                current_joint_positions=self.current,
            )
        self.assertIn("joint3=0.030000", str(caught.exception))
        self.assertIn("closed-loop correction envelope", str(caught.exception))

    def test_return_does_not_correct_drift_beyond_accepted_tolerance(self):
        current = dict(self.current)
        current["joint3"] = 0.04
        rows = [list(row) for row in self.rows]
        rows[0][2] = 0.04
        rows[1][2] = 0.03
        metrics = validate_trajectory(
            make_trajectory(ARM_JOINTS, rows, self.times), current, self.target
        )
        with self.assertRaises(SGR532TrajectoryError) as caught:
            validate_closed_loop_joint_motion(
                metrics,
                ("joint6",),
                reference_joint_positions=self.reference,
                current_joint_positions=current,
            )
        self.assertIn("feedback drift exceeds", str(caught.exception))
        self.assertIn("joint3=0.040000", str(caught.exception))

    def test_return_keeps_planning_tolerance_floor(self):
        current = dict(self.current)
        current["joint3"] = 0.002
        for value, allowed in ((0.009, True), (0.012, False)):
            rows = [list(row) for row in self.rows]
            rows[0][2] = 0.002
            rows[1][2] = value
            metrics = validate_trajectory(
                make_trajectory(ARM_JOINTS, rows, self.times),
                current,
                self.target,
            )
            if allowed:
                result = validate_closed_loop_joint_motion(
                    metrics,
                    ("joint6",),
                    reference_joint_positions=self.reference,
                    current_joint_positions=current,
                )
                self.assertAlmostEqual(
                    result["allowed_abs_deviation_rad"]["joint3"], 0.01
                )
            else:
                with self.assertRaises(SGR532TrajectoryError):
                    validate_closed_loop_joint_motion(
                        metrics,
                        ("joint6",),
                        reference_joint_positions=self.reference,
                        current_joint_positions=current,
                    )


class LimitsAndPoseNameTest(unittest.TestCase):
    def test_arm_limits(self):
        values = validate_arm_joint_positions({name: 0.0 for name in ARM_JOINTS})
        self.assertEqual(set(values), set(ARM_JOINTS))
        bad = {name: 0.0 for name in ARM_JOINTS}
        bad["joint1"] = 2.1
        with self.assertRaises(SGR532APIError):
            validate_arm_joint_positions(bad)
        with self.assertRaises(SGR532APIError):
            validate_arm_joint_positions({})

    def test_pose_names(self):
        self.assertEqual(validate_pose_name("  teach_a-1.0  "), "teach_a-1.0")
        self.assertEqual(validate_pose_name("示教点_A"), "示教点_A")
        for bad in ("", "   ", "a/b", "a\\b", "..", "x" * 81):
            with self.assertRaises(SGR532PoseError):
                validate_pose_name(bad)


class ClosedLoopAPIPathTest(unittest.TestCase):
    def _api(self, rows):
        original = {name: 0.0 for name in ARM_JOINTS}
        current = dict(original)
        current["joint3"] = 0.021889
        current["joint6"] = 0.10
        target = dict(original)
        trajectory = make_robot_trajectory(ARM_JOINTS, rows, [0.0, 1.0, 2.0, 3.0])
        state = {
            name: current[name] for name in ARM_JOINTS
        }
        state["joint_gripper_left"] = 0.0
        state["joint_gripper_right"] = 0.0
        api = object.__new__(SGR532MotionAPI)
        calls: list[str] = []

        def send_goal(client, goal, kind, op_seq, timeout):
            calls.append(kind)
            if kind == "plan_only":
                return {
                    "accepted": True,
                    "timed_out": False,
                    "cancelled": False,
                    "cancel_requested": False,
                    "result": SimpleNamespace(
                        status=4,
                        result=SimpleNamespace(
                            error_code=SimpleNamespace(val=1),
                            planned_trajectory=trajectory,
                        ),
                    ),
                    "error": None,
                }
            state.update(target)
            return {
                "accepted": True,
                "timed_out": False,
                "cancelled": False,
                "cancel_requested": False,
                "result": SimpleNamespace(
                    status=4,
                    result=SimpleNamespace(error_code=SimpleNamespace(val=1)),
                ),
                "error": None,
            }

        api._state = state
        api._calls = calls
        api._move_client = object()
        api._execute_client = object()
        api.get_joint_positions = lambda: dict(state)
        api._begin_motion = lambda: (0, None)
        api._finish_motion = lambda _done: None
        api._is_cancelled = lambda _seq: False
        api._make_move_goal = lambda _target, plan_only: SimpleNamespace(
            plan_only=plan_only
        )
        api._send_goal = send_goal
        api._state_for_result = lambda: {}
        api._wait_arm_stable = lambda **_kwargs: (
            {name: target[name] for name in ARM_JOINTS},
            0.0,
        )
        return api, original, target, current

    def test_move_to_joint_positions_wires_closed_loop_reference(self):
        rows = [
            [0.0, 0.0, 0.021889, 0.0, 0.0, 0.10],
            [0.0, 0.0, 0.014000, 0.0, 0.0, 0.06],
            [0.0, 0.0, 0.006000, 0.0, 0.0, 0.03],
            [0.0, 0.0, 0.000000, 0.0, 0.0, 0.00],
        ]
        api, original, target, _current = self._api(rows)
        result = api.move_to_joint_positions(
            target,
            allowed_joint_names=("joint6",),
            joint_scope_reference=original,
        )
        self.assertTrue(result["ok"], result)
        self.assertEqual(api._calls, ["plan_only", "execute_trajectory"])
        self.assertEqual(
            result["allowed_joint_scope"]["mode"], "closed_loop_reference"
        )
        self.assertAlmostEqual(
            result["closed_loop_joint_correction"][
                "current_abs_deviation_from_reference_rad"
            ]["joint3"],
            0.021889,
        )

    def test_move_to_joint_positions_rejects_expanded_drift_before_execute(self):
        rows = [
            [0.0, 0.0, 0.021889, 0.0, 0.0, 0.10],
            [0.0, 0.0, 0.030000, 0.0, 0.0, 0.05],
            [0.0, 0.0, 0.000000, 0.0, 0.0, 0.00],
            [0.0, 0.0, 0.000000, 0.0, 0.0, 0.00],
        ]
        api, original, target, _current = self._api(rows)
        result = api.move_to_joint_positions(
            target,
            allowed_joint_names=("joint6",),
            joint_scope_reference=original,
        )
        self.assertFalse(result["ok"])
        self.assertEqual(result["stage"], "validate")
        self.assertIn("closed-loop correction envelope", result["error"])
        self.assertEqual(api._calls, ["plan_only"])
        self.assertNotIn("execution", result)


class GoalConstructionTest(unittest.TestCase):
    def test_arm_goal_always_constrains_all_six_joints(self):
        api = object.__new__(SGR532MotionAPI)
        target = {name: 0.0 for name in ARM_JOINTS}
        target["joint6"] = -0.10
        goal = api._make_move_goal(target, True)
        self.assertEqual(goal.request.group_name, "sagittarius_arm")
        self.assertTrue(goal.planning_options.plan_only)
        self.assertEqual(len(goal.request.goal_constraints), 1)
        constraints = goal.request.goal_constraints[0].joint_constraints
        self.assertEqual([c.joint_name for c in constraints], list(ARM_JOINTS))
        for c in constraints:
            self.assertAlmostEqual(c.position, target[c.joint_name])
            self.assertGreater(c.weight, 0.0)


class GripperConversionTest(unittest.TestCase):
    def test_sdk_feedback_and_command_round_trip(self):
        self.assertAlmostEqual(gripper_raw_to_position(0), 0.0)
        self.assertAlmostEqual(
            gripper_raw_to_position(588),
            GRIPPER_SDK_EFFECTIVE_MIN_M,
            places=9,
        )
        self.assertAlmostEqual(gripper_raw_to_position(900), -0.026)
        self.assertAlmostEqual(gripper_position_to_raw(-0.016), 553.92)
        self.assertAlmostEqual(gripper_position_to_raw(-0.028), 969.36)

    def test_conservative_gripper_targets(self):
        lo, hi = GRIPPER_EFFECTIVE_RANGE_M
        self.assertLess(lo, GRIPPER_CLOSE_POSITION_M)
        self.assertLess(GRIPPER_CLOSE_POSITION_M, hi)
        self.assertAlmostEqual(validate_gripper_target(0.0), 0.0)
        self.assertAlmostEqual(
            validate_gripper_target(GRIPPER_CLOSE_POSITION_M),
            GRIPPER_CLOSE_POSITION_M,
        )
        with self.assertRaises(SGR532APIError):
            validate_gripper_target(-0.028)
        with self.assertRaises(SGR532APIError):
            validate_gripper_target(0.001)

    def test_nominal_state_and_model_opening(self):
        self.assertEqual(gripper_nominal_state(0.0), "open")
        self.assertEqual(gripper_nominal_state(-0.016), "closed")
        self.assertEqual(gripper_nominal_state(-0.008), "partial")
        self.assertAlmostEqual(GRIPPER_MODEL_FULL_OPENING_M, 0.046)

    def test_identity_quaternion_rpy(self):
        roll, pitch, yaw = _rpy_from_quaternion(0.0, 0.0, 0.0, 1.0)
        self.assertAlmostEqual(roll, 0.0)
        self.assertAlmostEqual(pitch, 0.0)
        self.assertAlmostEqual(yaw, 0.0)


if __name__ == "__main__":
    unittest.main()
