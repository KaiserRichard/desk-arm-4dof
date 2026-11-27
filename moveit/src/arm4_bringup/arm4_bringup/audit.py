"""Validate the seeded motion receipt independently of process exit status."""
import csv
import json

import numpy as np
from action_msgs.msg import GoalStatus
from moveit_msgs.msg import MoveItErrorCodes

from arm4_bringup.cycle import LEG_NAMES, TRIALS, cycle_targets, load_recipe, pick_positions
from arm4_description.reference import load_reference

GOAL_TOLERANCE = 0.005


def audit_live(output):
    with (output / "mock_cycles.csv").open(newline="") as stream:
        cycles = list(csv.DictReader(stream))
    with (output / "planned_joint_trajectories.csv").open(newline="") as stream:
        paths = {(int(row["trial [COMPUTED]"]), row["leg"]) for row in csv.DictReader(stream)}
    with (output / "leg_receipts.jsonl").open() as stream:
        receipts = [json.loads(line) for line in stream]
    from ament_index_python.packages import get_package_share_path
    recipe = load_recipe(get_package_share_path("arm4_bringup") / "inputs/reference_cycle.csv")
    kin = load_reference()
    picks = pick_positions(recipe, TRIALS)
    expected = {(index, leg): target for index, pick in enumerate(picks, 1)
                for leg, _, target, _ in cycle_targets(recipe, pick, kin)}
    action_status = GoalStatus.STATUS_SUCCEEDED
    moveit_code = MoveItErrorCodes.SUCCESS
    action_success = {"accepted": True, "action_status [COMPUTED]": action_status,
                      "moveit_code [COMPUTED]": moveit_code}
    passed_cycles = sum(row["status"] == "passed" and
                        int(row["planned_legs [COMPUTED]"]) == len(LEG_NAMES) and
                        int(row["executed_legs [COMPUTED]"]) == len(LEG_NAMES) and
                        int(row["trial [COMPUTED]"]) == index and
                        np.array_equal([float(row["pick_x_m [COMPUTED]"]), float(row["pick_y_m [COMPUTED]"])], pick)
                        for index, (row, pick) in enumerate(zip(cycles, picks), 1))
    accepted = {"plan": 0, "execution": 0}
    confirmed = 0
    max_error = 0.0
    last_sample = -1
    for row, (key, target) in zip(receipts, expected.items()):
        for action in accepted:
            accepted[action] += row[action] == action_success
        measured = np.asarray(row["measured_rad [COMPUTED]"])
        error = float(np.max(np.abs(measured - target))) if measured.shape == target.shape else np.inf
        result_sample, endpoint_sample = row["sample_at_result [COMPUTED]"], row["endpoint_sample [COMPUTED]"]
        if (key == (row["trial [COMPUTED]"], row["leg"]) and np.isfinite(error) and
                np.array_equal(target, row["requested_rad [COMPUTED]"]) and
                last_sample <= result_sample < endpoint_sample and error <= GOAL_TOLERANCE and
                error == row["max_error_rad [COMPUTED]"] and row["execution"] == action_success):
            confirmed += 1
        if np.isfinite(error):
            max_error = max(max_error, error)
        last_sample = endpoint_sample
    return {"cycles_passed [COMPUTED]": passed_cycles, "cycles_expected [FROM FILE: cycle.py]": TRIALS,
            "plans_accepted_and_succeeded [COMPUTED]": accepted["plan"],
            "executions_accepted_and_succeeded [COMPUTED]": accepted["execution"],
            "fresh_endpoints_within_tolerance [COMPUTED]": confirmed, "max_endpoint_error_rad [COMPUTED]": max_error,
            "passed": (passed_cycles == len(cycles) == TRIALS and paths == expected.keys() and
                       all(count == len(expected) for count in accepted.values()) and
                       confirmed == len(receipts) == len(expected))}
