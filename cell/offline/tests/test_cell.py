from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest

import campaign
import run_cell as cell
from contracts import Cursor, Goal, ack_step, step as wire_step


@pytest.fixture
def route():
    return (replace(cell.HOME, label="grasp_dwell", action="attach"),
            replace(cell.HOME, label="place_dwell", action="detach"), cell.HOME)


def test_cell_requires_release_and_measured_home(route):
    state = cell.step(cell.Cell(), route, "plan")
    events = ("dispatch", "measured", "attach", "dispatch", "measured", "detach", "dispatch")
    for event in events:
        state = cell.step(state, route, event)
    assert state == cell.Cell(2, "moving", "released")
    assert cell.step(state, route, "measured") == cell.Cell(3, "done", "released")


@pytest.mark.parametrize("invalid", ("missing_attach", "missing_release", "wrong_phase", "no_home", "duplicate"))
def test_invalid_route_latches_hold(route, invalid):
    invalid_routes = dict(missing_attach=route[1:], missing_release=route[::2],
                          wrong_phase=(replace(route[0], label="lift"), *route[1:]),
                          no_home=route[:2], duplicate=(route[0], *route))
    hold = cell.step(cell.Cell(), invalid_routes[invalid], "plan")
    assert hold.stage == "hold"
    assert cell.step(hold, route, "plan") == hold


def test_payload_before_measured_motion_latches_hold(route):
    state = cell.step(cell.Cell(), route, "plan")
    moving = cell.step(state, route, "dispatch")
    assert cell.step(moving, route, "attach").stage == "hold"


def test_native_fault_never_resumes(route):
    ready = cell.step(cell.Cell(), route, "plan")
    fault = cell.step(ready, route, "fault")
    assert fault.stage == "fault"
    assert cell.step(fault, route, "dispatch") == fault


def test_camera_rejection_never_dispatches(route):
    hold = cell.step(cell.Cell(), (), "reject")
    assert hold.stage == "hold" and cell.step(hold, route, "dispatch") == hold


@pytest.mark.parametrize("action,previous,sim,readback,command,expected", (
    ("attach", 0, .5, .5, .5, True), ("attach", 0, .25, .5, .5, False),
    ("attach", .5, .5, .5, .5, False), ("attach", 0, .5, 0, .5, False),
    ("detach", .5, 0, 0, 0, True), ("detach", .5, 0, .5, 0, False),
    ("detach", 0, 0, 0, 0, False), ("unknown", 0, 0, 0, 0, False),
))
def test_payload_requires_independent_values(action, previous, sim, readback, command, expected):
    assert cell.payload_transition(previous, sim, readback, command, action, .5) == expected


def test_named_wire_and_ack_identity():
    codec = cell.codec
    names = cell.JOINT_NAMES[::-1]
    goal = Goal(names, tuple(cell.HOME.q[::-1]), "rad", 1.5, 9, 2000, 5000)
    decision = wire_step(Cursor(), goal, cell.JOINT_NAMES, cell.LIMITS, permit=True)
    msg, seq, stamp, payload = codec.decode_frame(decision.frame[:-1])
    assert (msg, seq, stamp, payload) == (codec.CMD_MOVE_JOINT, 9, 5000, codec.p_move_joint(cell.HOME.q, 1.5))
    ack = dict(seq=seq, msg=msg, duration=1.625, code=0)
    assert ack_step(decision.cursor, dict(ack, msg=codec.CMD_HOME)).cursor.pending == goal
    assert ack_step(decision.cursor, dict(ack, seq=7)).cursor.pending == goal
    assert ack_step(decision.cursor, dict(ack, code=2)).cursor.hold
    assert ack_step(decision.cursor, dict(ack, duration=float("nan"))).cursor.hold
    assert ack_step(decision.cursor, ack).accepted_duration_s == 1.625


def test_wire_rejects_nonfinite_wrong_units_or_stale_observation():
    goal = Goal(cell.JOINT_NAMES, cell.HOME.q, "rad", 1.5, 9, 2000, 5000)
    for invalid in (replace(goal, positions=(float("inf"), *goal.positions[1:])), replace(goal, unit="deg"),
                    replace(goal, observation_us=5001)):
        decision = wire_step(Cursor(), invalid, cell.JOINT_NAMES, cell.LIMITS, permit=True)
        assert decision.cursor.hold and decision.frame == b""


def test_completion_requires_elapsed_time_queue_and_measured_rest():
    target = np.asarray(cell.HOME.q)
    data = SimpleNamespace(qpos=target.copy(), qvel=np.zeros(len(target)))
    fw = SimpleNamespace(ref=lambda: (target, np.zeros(len(target))), flags=lambda: cell.preflight.FIL_TRAJ_IDLE)
    run = SimpleNamespace(plant=SimpleNamespace(data=data), fw=fw)
    status = dict(time_ms=21, state=cell.fil.ST_RUN, depth=0, flags=cell.codec.FLAG_TRAJ_IDLE)
    assert cell.completion_evidence(run, status, target, 20)
    assert not cell.completion_evidence(run, status, target, 21)
    assert not cell.completion_evidence(run, dict(status, depth=1), target, 20)
    data.qvel[0] = .2
    assert not cell.completion_evidence(run, status, target, 20)
    data.qvel[0] = 0
    data.qpos[0] += .04
    assert not cell.completion_evidence(run, status, target, 20)


def test_frozen_counts_order_and_native_pairs(tmp_path):
    rows = cell.cases()
    assert len(rows) == 500 and rows[0]["case_id"] == "N001" and rows[-1]["case_id"] == "F100"
    jobs = campaign.native_jobs(rows, tmp_path)
    assert len(jobs) == 10
    assert len({case["stratum"] for case, _, _, _ in jobs}) == 5
    assert all(case["group"] == "nominal" and kind in {"estop", "host_loss"} for case, kind, _, _ in jobs)


def test_unrun_receipt_blocks_coverage(tmp_path):
    case = cell.cases()[0]
    missing = campaign.empty((case, None, tmp_path, case["case_id"]))
    result = campaign.summarize([missing], 1, 0)
    assert result["unrun_ids"] == [case["case_id"]] and not result["gates"]["coverage"]
