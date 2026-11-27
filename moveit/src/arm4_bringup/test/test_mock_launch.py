import csv
import importlib.util
import json
import os
from pathlib import Path
import unittest

from ament_index_python.packages import get_package_share_directory
import launch
import launch_testing
from launch.actions import OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable, TimerAction
from launch.event_handlers import OnProcessExit
from launch.events.process import ProcessExited
from launch_testing.markers import keep_alive

from arm4_bringup.audit import audit_live
from arm4_bringup.cycle import LEG_NAMES, TRIALS
from arm4_bringup.lifecycle import ACTIVATED


def poll_runner_shutdown(context):
    if not context.is_shutdown:
        return [TimerAction(period=0.25, actions=[OpaqueFunction(function=poll_runner_shutdown)])]


@keep_alive
def generate_test_description():
    path = Path(get_package_share_directory("arm4_bringup")) / "launch/demo.launch.py"
    spec = importlib.util.spec_from_file_location("arm4_demo_launch", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    output = Path(os.environ.get("ARM4_LIVE_RESULTS", "mock_launch_results")).resolve()
    actions, lifecycle = module.mock_cycle(str(output), TRIALS, "12")
    wake_runner = RegisterEventHandler(OnProcessExit(
        target_action=lifecycle.components["robot_state_publisher"],
        on_exit=[OpaqueFunction(function=poll_runner_shutdown)]))
    return launch.LaunchDescription([
        SetEnvironmentVariable("ROS_LOCALHOST_ONLY", "1"), wake_runner, *actions, launch_testing.actions.ReadyToTest(),
    ]), {"demo": lifecycle.components["demo"], "spawner": lifecycle.components["spawner"],
         "output": output, "components": lifecycle.components}


class TestMockCycle(unittest.TestCase):
    def test_seeded_pick_and_place(self, proc_info, proc_output, demo, spawner, output, components):
        proc_info.assertWaitForShutdown(process=spawner, timeout=40)
        launch_testing.asserts.assertExitCodes(proc_info, process=spawner)
        proc_output.assertWaitFor(ACTIVATED.decode(), process=spawner, timeout=5)
        proc_info.assertWaitForShutdown(process=demo, timeout=180)
        launch_testing.asserts.assertExitCodes(proc_info, process=demo)
        proc_output.assertWaitFor(f"MOCK_CYCLES_OK {TRIALS}", process=demo, timeout=5)
        with (output / "mock_cycles.csv").open(newline="") as stream:
            rows = list(csv.DictReader(stream))
        self.assertEqual(len(rows), TRIALS)
        self.assertEqual(len({(row["pick_x_m [COMPUTED]"], row["pick_y_m [COMPUTED]"]) for row in rows}), TRIALS)
        for row in rows:
            self.assertEqual(row["status"], "passed")
            self.assertEqual(int(row["planned_legs [COMPUTED]"]), len(LEG_NAMES))
            self.assertEqual(int(row["executed_legs [COMPUTED]"]), len(LEG_NAMES))
        with (output / "planned_joint_trajectories.csv").open(newline="") as stream:
            paths = {(int(row["trial [COMPUTED]"]), row["leg"]) for row in csv.DictReader(stream)}
        self.assertEqual(paths, {(index, leg) for index in range(1, TRIALS + 1) for leg in LEG_NAMES})
        self.assertTrue(audit_live(output)["passed"])
        for action in components.values():
            proc_info.assertWaitForShutdown(process=action, timeout=20)


@launch_testing.post_shutdown_test()
class TestComponentExits(unittest.TestCase):
    def test_every_child_exit(self, proc_info, output, components):
        receipt = json.loads((output / "component_exits.json").read_text())
        self.assertEqual(set(components.values()), set(proc_info.processes()))
        self.assertEqual(set(receipt["children"]), set(components))
        for name, action in components.items():
            with self.subTest(component=name):
                self.assertIsInstance(proc_info[action], ProcessExited)
                self.assertEqual(proc_info[action].returncode, 0)
                self.assertEqual(action.return_code, 0)
                self.assertEqual(receipt["children"][name]["pid [COMPUTED]"], proc_info[action].pid)
                self.assertIn("kernel_exit_s [COMPUTED]", receipt["children"][name])
        launch_testing.asserts.assertExitCodes(proc_info)
        self.assertTrue(receipt["clean"], receipt["errors"])
