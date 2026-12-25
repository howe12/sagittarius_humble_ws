#!/usr/bin/env python3
"""Direct real-robot MoveGroup action client for SGR532 validation."""
import sys
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from action_msgs.msg import GoalStatus
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint
from sensor_msgs.msg import JointState

JOINTS = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]


class RealMoveGroupClient(Node):
    def __init__(self):
        super().__init__("nxm_real_moveit_test_client")
        self.client = ActionClient(self, MoveGroup, "/move_action")
        self.latest = None
        self.latest_time = 0.0
        self.create_subscription(JointState, "/sgr532/joint_states", self._joint_cb, 20)

    def _joint_cb(self, msg):
        self.latest = {n: float(p) for n, p in zip(msg.name, msg.position)}
        self.latest_time = time.monotonic()

    def spin(self, timeout=0.05):
        rclpy.spin_once(self, timeout_sec=timeout)

    def wait_current(self, timeout=5.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self.spin(0.05)
            if self.latest is not None and time.monotonic() - self.latest_time < 0.5:
                return dict(self.latest)
        return None

    def wait_server(self, timeout=15.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self.spin(0.1)
            if self.client.server_is_ready():
                return True
        return False

    def make_goal(self, target6, plan_only, start):
        goal = MoveGroup.Goal()
        req = goal.request
        req.group_name = "sagittarius_arm"
        req.num_planning_attempts = 10
        req.allowed_planning_time = 5.0
        req.max_velocity_scaling_factor = 0.1
        req.max_acceleration_scaling_factor = 0.1
        c = Constraints()
        for name in JOINTS:
            jc = JointConstraint()
            jc.joint_name = name
            jc.position = float(target6) if name == "joint6" else float(start[name])
            tol = 0.01 if name == "joint6" else 0.03
            jc.tolerance_above = tol
            jc.tolerance_below = tol
            jc.weight = 1.0
            c.joint_constraints.append(jc)
        req.goal_constraints.append(c)
        goal.planning_options.plan_only = bool(plan_only)
        goal.planning_options.replan = False
        goal.planning_options.replan_attempts = 0
        return goal

    def wait_result(self, future, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self.spin(0.05)
            if future.done():
                return future.result()
        return None

    def send(self, goal, timeout=45.0):
        if not self.wait_server():
            return None
        send_future = self.client.send_goal_async(goal)
        end = time.monotonic() + 15.0
        while time.monotonic() < end:
            self.spin(0.05)
            if send_future.done():
                break
        if not send_future.done():
            return None
        gh = send_future.result()
        if gh is None or not gh.accepted:
            return None
        return self.wait_result(gh.get_result_async(), timeout)

    def wait_joint6(self, target, tol=0.02, timeout=10.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self.spin(0.05)
            if self.latest is not None and abs(self.latest["joint6"] - target) <= tol:
                return True
        return False

    def traj_stats(self, traj, start):
        jt = traj.joint_trajectory
        if not jt.points:
            return None, {}
        deltas = {}
        for name in JOINTS:
            if name not in jt.joint_names or name not in start:
                continue
            idx = list(jt.joint_names).index(name)
            vals = [p.positions[idx] for p in jt.points if len(p.positions) > idx]
            if vals:
                deltas[name] = max(abs(v - start[name]) for v in vals)
        return len(jt.points), deltas

    def alive(self):
        self.spin(0.05)
        return self.client.server_is_ready()


def print_state(label, state):
    if state is None:
        print(f"{label}: NO_JOINT_STATE", flush=True)
        return
    vals = ["%s=%.4f" % (n, state[n]) for n in JOINTS if n in state]
    print(f"{label}: " + " ".join(vals), flush=True)


def main():
    args = sys.argv[1:]
    if not args:
        print("usage: real_moveit_test_client.py plan-check <target6> | run <t1> <t2> <t3>", flush=True)
        return 2
    mode = args[0]
    rclpy.init()
    node = RealMoveGroupClient()
    try:
        if not node.wait_server():
            print("MOVE_SERVER_NOT_READY", flush=True)
            return 1
        if mode == "plan-check":
            target = float(args[1])
            start = node.wait_current()
            if start is None:
                print("NO_CURRENT_STATE", flush=True)
                return 1
            print_state("START", start)
            res = node.send(node.make_goal(target, True, start), timeout=30.0)
            if res is None:
                print("PLAN_NO_RESULT", flush=True)
                return 1
            err = res.result.error_code.val
            pts, deltas = node.traj_stats(res.result.planned_trajectory, start)
            print(f"PLAN_CHECK status={res.status} error_code={err} points={pts}", flush=True)
            print("PLAN_DELTAS " + " ".join(f"{n}={v:.4f}" for n, v in deltas.items()), flush=True)
            print("PLAN_CHECK_OK" if res.status == GoalStatus.STATUS_SUCCEEDED and err == 1 and pts else "PLAN_CHECK_FAIL", flush=True)
            return 0 if (res.status == GoalStatus.STATUS_SUCCEEDED and err == 1 and pts) else 1
        if mode == "run":
            targets = [float(x) for x in args[1:4]]
            if len(targets) != 3:
                print("need 3 targets", flush=True)
                return 2
            ok = True
            for i, target in enumerate(targets, 1):
                start = node.wait_current()
                print_state(f"RUN_{i}_BEFORE", start)
                if start is None:
                    print(f"RUN_{i}: NO_CURRENT_STATE", flush=True)
                    ok = False
                    break
                res = node.send(node.make_goal(target, False, start), timeout=45.0)
                if res is None:
                    print(f"RUN_{i}: NO_RESULT", flush=True)
                    ok = False
                    break
                err = res.result.error_code.val
                pts, deltas = node.traj_stats(res.result.planned_trajectory, start)
                print(f"RUN_{i}: RESULT status={res.status} error_code={err} points={pts}", flush=True)
                print("RUN_%d_TRAJ_DELTAS " % i + " ".join(f"{n}={v:.4f}" for n, v in deltas.items()), flush=True)
                if res.status != GoalStatus.STATUS_SUCCEEDED or err != 1:
                    ok = False
                    break
                reached = node.wait_joint6(target, tol=0.02, timeout=10.0)
                after = node.wait_current()
                print_state(f"RUN_{i}_AFTER", after)
                print(f"RUN_{i}: JOINT6_REACHED={reached} MOVE_ALIVE={node.alive()}", flush=True)
                if not reached or not node.alive():
                    ok = False
                    break
            print("REAL_THREE_OK" if ok and node.alive() else "REAL_RUN_ABORTED", flush=True)
            return 0 if (ok and node.alive()) else 1
        print("unknown mode", mode, flush=True)
        return 2
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    sys.exit(main())
