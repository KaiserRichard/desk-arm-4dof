import json
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

from launch import LaunchDescription, LaunchService
from launch.actions import ExecuteProcess
import numpy as np
import pytest
import yaml

from arm4_bringup.cycle import LEG_NAMES, TRIALS, cycle_targets, load_recipe, pick_positions
from arm4_bringup.lifecycle import Lifecycle, STOP_ORDER, exit_errors
from arm4_description.reference import NAMES, load_reference

ROOT = Path(__file__).resolve().parents[2]


def test_recipe_seed_and_targets():
    kin = load_reference(ROOT / "arm4_description/inputs")
    recipe = load_recipe(ROOT / "arm4_bringup/inputs/reference_cycle.csv")
    picks = pick_positions(recipe, TRIALS)
    np.testing.assert_array_equal(picks, pick_positions(recipe, TRIALS))
    assert len({tuple(pick) for pick in picks}) == TRIALS
    for pick in picks:
        steps = list(cycle_targets(recipe, pick, kin))
        assert tuple(item[0] for item in steps) == LEG_NAMES
        np.testing.assert_array_equal(steps[0][1], recipe.home)
        np.testing.assert_array_equal(steps[-1][2], recipe.home)
        for index, (_, start, target, _) in enumerate(steps):
            assert np.all(target >= kin.LIMITS[:, 0]) and np.all(target <= kin.LIMITS[:, 1])
            if index:
                np.testing.assert_array_equal(start, steps[index - 1][2])
        np.testing.assert_allclose(kin.fk(steps[1][2]), (*pick, *recipe.down[2:]), atol=1e-9, rtol=0)
        assert steps[1][3] > 0 and steps[3][3] > 0


def test_config_names_and_home_agree():
    configs = ROOT / "arm4_moveit_config/config"
    with (configs / "moveit_controllers.yaml").open() as stream:
        moveit = yaml.safe_load(stream)["moveit_simple_controller_manager"]["arm_controller"]
    with (ROOT / "arm4_bringup/config/ros2_controllers.yaml").open() as stream:
        control = yaml.safe_load(stream)["arm_controller"]["ros__parameters"]
    urdf = ET.parse(ROOT / "arm4_description/urdf/arm4.urdf")
    srdf = ET.parse(configs / "arm4.srdf")
    assert tuple(moveit["joints"]) == tuple(control["joints"]) == NAMES
    initial = {joint.get("name"): float(joint.find("state_interface/param").text)
               for joint in urdf.findall("ros2_control/joint")}
    home = {joint.get("name"): float(joint.get("value")) for joint in srdf.findall("group_state/joint")}
    assert initial == home
    assert urdf.findtext("ros2_control/hardware/plugin") == "mock_components/GenericSystem"


@pytest.mark.parametrize("return_code", [0, 7])
def test_observer_preserves_real_exit_code(tmp_path, return_code):
    child = ExecuteProcess(cmd=[sys.executable, "-c", "import sys, time; time.sleep(0.15); sys.exit(int(sys.argv[1]))",
                                str(return_code)])
    observer = Lifecycle({"spawner": child}, tmp_path, trials=0)
    service = LaunchService()
    service.include_launch_description(LaunchDescription([*observer.actions(), child]))
    assert service.run() == 0
    receipt = json.loads((tmp_path / "component_exits.json").read_text())
    row = receipt["children"]["spawner"]
    assert row["event_exit_code [COMPUTED]"] == row["transport_exit_code [COMPUTED]"] == return_code
    assert row["kernel_exit_s [COMPUTED]"] <= row["event_exit_s [COMPUTED]"]
    assert not receipt["clean"]
    assert not receipt["checks"]["activated"]


def test_observer_rejects_missing_event_and_escalation():
    row = {"kernel_exit_s [COMPUTED]": 0.1, "event_exit_code [COMPUTED]": 0, "transport_exit_code [COMPUTED]": 0}
    children = {name: dict(row) for name in STOP_ORDER}
    signals = [{"component": name, "signal": "SIGINT"} for name in STOP_ORDER]
    assert not exit_errors(children, signals)
    escalation = {"component": "move_group", "signal": "SIGTERM"}
    assert exit_errors(children, [*signals, escalation])
    del children["move_group"]["event_exit_code [COMPUTED]"]
    assert exit_errors(children, signals)
