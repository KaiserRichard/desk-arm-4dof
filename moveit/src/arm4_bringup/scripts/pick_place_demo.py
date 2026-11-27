#!/usr/bin/env python3
"""Plan joint goals with MoveGroup and execute via the mock action server."""
import csv
import json
from pathlib import Path
import time

import numpy as np
import rclpy
import yaml
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import CollisionObject, Constraints, JointConstraint, MoveItErrorCodes
from moveit_msgs.srv import ApplyPlanningScene, GetStateValidity
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from geometry_msgs.msg import Pose

from arm4_bringup.cycle import cycle_targets, load_recipe, pick_positions
from arm4_description.reference import NAMES, load_reference

START_TIMEOUT = 20.0
GOAL_TOLERANCE = 0.005


class Demo(Node):
    def __init__(self):
        super().__init__("arm4_pick_place")
        self.declare_parameter("output_dir", "results/live")
        self.declare_parameter("trials", 1)
        self.latest = None
        self.samples = 0
        self.create_subscription(JointState, "/joint_states", self.on_state, qos_profile_sensor_data)
        self.move = ActionClient(self, MoveGroup, "/move_action")
        self.execute = ActionClient(self, ExecuteTrajectory, "/execute_trajectory")
        self.apply_scene = self.create_client(ApplyPlanningScene, "/apply_planning_scene")
        self.validity = self.create_client(GetStateValidity, "/check_state_validity")

    def on_state(self, state):
        positions = dict(zip(state.name, state.position))
        if all(name in positions for name in NAMES):
            sample = np.array([positions[name] for name in NAMES])
            if np.isfinite(sample).all():
                self.latest = sample
                self.samples += 1

    def wait(self, future, timeout, label):
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done():
            raise RuntimeError(f"Timed out: {label}")
        return future.result()

    def require_state(self, after=-1):
        deadline = time.monotonic() + START_TIMEOUT
        while self.latest is None or self.samples <= after:
            if time.monotonic() >= deadline or not rclpy.ok():
                raise RuntimeError("No fresh mock joint states")
            rclpy.spin_once(self, timeout_sec=0.1)
        return self.latest.copy()

    def action(self, client, goal, label, timeout, audit):
        handle = self.wait(client.send_goal_async(goal), START_TIMEOUT, label + " acceptance")
        audit["accepted"] = bool(handle.accepted)
        if not handle.accepted:
            raise RuntimeError(f"Goal rejected: {label}")
        try:
            response = self.wait(handle.get_result_async(), timeout, label + " result")
        except RuntimeError:
            self.wait(handle.cancel_goal_async(), START_TIMEOUT, label + " cancellation")
            raise
        audit.update({"action_status [COMPUTED]": response.status,
                      "moveit_code [COMPUTED]": response.result.error_code.val})
        if (response.status != GoalStatus.STATUS_SUCCEEDED or
                response.result.error_code.val != MoveItErrorCodes.SUCCESS):
            raise RuntimeError(f"{label} failed: MoveIt code {response.result.error_code.val}")
        return response.result

    def prepare(self, table):
        for client, label in ((self.move, "MoveGroup"), (self.execute, "ExecuteTrajectory")):
            if not client.wait_for_server(timeout_sec=START_TIMEOUT):
                raise RuntimeError(f"Action server unavailable: {label}")
        for client in (self.apply_scene, self.validity):
            if not client.wait_for_service(timeout_sec=START_TIMEOUT):
                raise RuntimeError("MoveGroup planning scene services unavailable")
        request = ApplyPlanningScene.Request()
        request.scene.is_diff = True
        request.scene.robot_state.is_diff = True
        box = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=table["size_m"])
        pose = Pose()
        pose.orientation.w = 1.0
        pose.position.x, pose.position.y, pose.position.z = table["center_m"]
        obstacle = CollisionObject(id="table", operation=CollisionObject.ADD, primitives=[box], primitive_poses=[pose])
        obstacle.header.frame_id = "base_link"
        request.scene.world.collision_objects = [obstacle]
        if not self.wait(self.apply_scene.call_async(request), START_TIMEOUT, "apply table").success:
            raise RuntimeError("MoveGroup did not apply the collision table")

    def plan(self, current, target, audit):
        goal = MoveGroup.Goal()
        goal.planning_options.plan_only = True
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True
        request = goal.request
        request.group_name = "arm"
        request.pipeline_id = "ompl"
        request.planner_id = "RRTConnect"
        request.start_state.is_diff = True
        request.start_state.joint_state = JointState(name=list(NAMES), position=current.tolist())
        request.num_planning_attempts = 1
        request.allowed_planning_time = 2.0
        request.max_velocity_scaling_factor = 0.45
        request.max_acceleration_scaling_factor = 0.45
        request.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=name, position=float(position), tolerance_above=0.0001,
                            tolerance_below=0.0001, weight=1.0)
            for name, position in zip(NAMES, target)])]
        return self.action(self.move, goal, "plan", START_TIMEOUT, audit)

    def check(self, trajectory, current, target, limits):
        if set(trajectory.joint_names) != set(NAMES) or len(trajectory.joint_names) != len(NAMES):
            raise RuntimeError("Unexpected planned joint names")
        if len(trajectory.points) < 2:
            raise RuntimeError("MoveGroup returned fewer than two trajectory points")
        order = [trajectory.joint_names.index(name) for name in NAMES]
        positions = np.asarray([point.positions for point in trajectory.points])[:, order]
        times = np.array([point.time_from_start.sec + point.time_from_start.nanosec * 1e-9
                          for point in trajectory.points])
        if (not np.isfinite(positions).all() or np.any(positions < limits[:, 0]) or
                np.any(positions > limits[:, 1]) or np.any(np.diff(times) <= 0) or times[0] < 0):
            raise RuntimeError("Plan violates position or timestamp bounds")
        if not (np.allclose(positions[0], current, atol=GOAL_TOLERANCE, rtol=0) and
                np.allclose(positions[-1], target, atol=GOAL_TOLERANCE, rtol=0)):
            raise RuntimeError("Plan does not match the measured start and requested endpoint")
        for position in positions:
            request = GetStateValidity.Request(group_name="arm")
            request.robot_state.is_diff = True
            request.robot_state.joint_state = JointState(name=list(NAMES), position=position.tolist())
            if not self.wait(self.validity.call_async(request), START_TIMEOUT, "state validity").valid:
                raise RuntimeError("MoveGroup rejected a planned waypoint as invalid")
        return times, positions, order

    def run(self):
        bringup = Path(get_package_share_directory("arm4_bringup"))
        config = Path(get_package_share_directory("arm4_moveit_config")) / "config"
        table = yaml.safe_load((config / "table.yaml").read_text())["table"]
        output_dir = Path(self.get_parameter("output_dir").value)
        output_dir.mkdir(parents=True, exist_ok=True)
        recipe = load_recipe(bringup / "inputs/reference_cycle.csv")
        kin = load_reference()
        trials = pick_positions(recipe, self.get_parameter("trials").value)
        self.prepare(table)
        if not np.allclose(self.require_state(), recipe.home, atol=GOAL_TOLERANCE, rtol=0):
            raise RuntimeError("Mock initial joint state does not match A2 home")
        with (output_dir / "planned_joint_trajectories.csv").open("w", newline="") as paths, \
                (output_dir / "mock_cycles.csv").open("w", newline="") as summary, \
                (output_dir / "leg_receipts.jsonl").open("w", buffering=1) as receipts:
            path_log, cycle_log = csv.writer(paths), csv.writer(summary)
            path_log.writerow(("trial [COMPUTED]", "leg", "time_s [COMPUTED]",
                               *(f"{name}_rad [COMPUTED]" for name in NAMES),
                               *(f"{name}_rad_s [COMPUTED]" for name in NAMES),
                               *(f"{name}_rad_s2 [COMPUTED]" for name in NAMES)))
            cycle_log.writerow(("trial [COMPUTED]", "pick_x_m [COMPUTED]", "pick_y_m [COMPUTED]",
                                "planned_legs [COMPUTED]", "executed_legs [COMPUTED]",
                                "planning_time_s [COMPUTED]", "max_goal_error_rad [COMPUTED]", "status"))
            for index, pick_xy in enumerate(trials, 1):
                planned = executed = 0
                planning_time = error = 0.0
                status = "failed"
                try:
                    for leg, _, target, dwell in cycle_targets(recipe, pick_xy, kin):
                        current = self.require_state(self.samples)
                        plan_audit, execution_audit = {}, {}
                        result = self.plan(current, target, plan_audit)
                        trajectory = result.planned_trajectory.joint_trajectory
                        times, positions, order = self.check(trajectory, current, target, kin.LIMITS)
                        planned += 1
                        planning_time += result.planning_time
                        for stamp, position, point in zip(times, positions, trajectory.points):
                            velocities = [point.velocities[joint] if point.velocities else "" for joint in order]
                            accelerations = [point.accelerations[joint] if point.accelerations else "" for joint in order]
                            path_log.writerow((index, leg, stamp, *position, *velocities, *accelerations))
                        paths.flush()
                        self.action(self.execute, ExecuteTrajectory.Goal(trajectory=result.planned_trajectory),
                                    f"execute {leg}", 2.0 * times[-1] + 5.0, execution_audit)
                        sample_at_result = self.samples
                        observed = self.require_state(sample_at_result)
                        leg_error = float(np.max(np.abs(observed - target)))
                        error = max(error, leg_error)
                        receipts.write(json.dumps({"trial [COMPUTED]": index, "leg": leg, "plan": plan_audit,
                            "execution": execution_audit, "sample_at_result [COMPUTED]": sample_at_result,
                            "endpoint_sample [COMPUTED]": self.samples,
                            "requested_rad [COMPUTED]": target.tolist(), "measured_rad [COMPUTED]": observed.tolist(),
                            "max_error_rad [COMPUTED]": leg_error}) + "\n")
                        if error > GOAL_TOLERANCE:
                            raise RuntimeError(f"{leg}: mock joint state missed goal tolerance")
                        executed += 1
                        time.sleep(dwell)
                    status = "passed"
                finally:
                    cycle_log.writerow((index, *pick_xy, planned, executed, planning_time, error, status))
                    summary.flush()
        self.get_logger().info(f"MOCK_CYCLES_OK {len(trials)} [COMPUTED]")


def main():
    rclpy.init()
    node = Demo()
    try:
        node.run()
        return 0
    except (RuntimeError, ValueError) as exc:
        node.get_logger().error(str(exc))
        return 1
    finally:
        node.execute.destroy()
        node.move.destroy()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
