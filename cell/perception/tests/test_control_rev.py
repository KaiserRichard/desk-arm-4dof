from dataclasses import replace

import numpy as np
import pytest

from a2.control import Mode, Reference, State
from a2.trajectory import DT
from arm4_perception.control_diagnostics import fixture
from arm4_perception.control_rev import Action, INTEGRAL_BOUND, Memory, ZERO, settings, step
from arm4_perception.grasp_planner import PARK, controller, hold_reference, positive_ik


@pytest.fixture
def setup():
    joints = tuple(positive_ik(PARK))
    return State(joints, ZERO, Mode.RUN), hold_reference(joints), settings(controller().limits)


def test_saturation_freezes_all_axes_then_integration_recovers(setup):
    measured, target, params = setup
    memory = Memory((.00001,) * 4, 0.)
    far = replace(target, q=tuple(np.asarray(target.q) + [.75, .20, -.20, .10]))
    limited = step(memory, measured, far, 0., params)
    assert limited.valid
    assert limited.raw != limited.torque
    assert np.all(abs(np.asarray(limited.torque)) <= params.limits.torque)
    assert limited.memory == memory
    close = replace(target, q=tuple(np.asarray(target.q) + [.0001, .0001, -.0001, .0001]))
    recovered = step(limited.memory, measured, close, 0., params)
    assert recovered.valid and recovered.raw == recovered.torque
    assert recovered.memory.integral == pytest.approx(np.asarray(memory.integral) + DT * (np.asarray(close.q) - target.q))
    assert step(memory, measured, far, 0., params) == limited


def test_state_bound_is_independent_of_torque_clipping(setup):
    measured, target, params = setup
    memory = Memory((INTEGRAL_BOUND - DT * .0001 / 2,) * 4, 0.)
    close = replace(target, q=tuple(np.asarray(target.q) + .0001))
    output = step(memory, measured, close, 0., replace(params, ki=0.))
    assert output.valid and output.raw == output.torque
    assert output.memory.integral == (INTEGRAL_BOUND,) * 4


def test_commanded_attach_release_and_hold_are_explicit(setup):
    measured, target, params = setup
    memory = Memory((.0001,) * 4, 0.)
    attach = step(memory, measured, target, .25, params)
    release = step(attach.memory, measured, target, 0., params)
    assert attach.valid and release.valid
    assert attach.memory.payload_command == .25 and release.memory.payload_command == 0.
    assert attach.memory.integral == release.memory.integral == ZERO
    assert attach.torque != release.torque
    held = step(memory, measured, target, 0., params, Action.HOLD)
    assert held.valid and held.memory.hold_q == target.q and held.memory.integral == ZERO
    other = replace(target, q=tuple(np.asarray(target.q) + .001))
    assert step(held.memory, measured, other, 0., params, Action.HOLD) == held
    assert not step(held.memory, measured, target, 0., params).valid
    reset = step(held.memory, measured, None, None, params, Action.RESET)
    assert reset.memory == Memory() and reset.torque == ZERO
    assert step(reset.memory, measured, target, 0., params).valid


@pytest.mark.parametrize("bad", ["state", "reference", "load", "memory", "unarmed", "moving_hold"])
def test_invalid_input_fallback_latches_until_reset(setup, bad):
    measured, target, params = setup
    memory, payload, action = Memory(), 0., Action.TRACK
    if bad == "state":
        measured = replace(measured, qd=(np.inf, *ZERO[1:]))
    elif bad == "reference":
        target = Reference(target.q, ZERO, (np.nan, *ZERO[1:]))
    elif bad == "load":
        payload = np.nan
    elif bad == "memory":
        memory = Memory((np.nan, *ZERO[1:]), 0.)
    elif bad == "unarmed":
        measured = replace(measured, mode=Mode.ARMED)
    else:
        target = replace(target, qd=(.001, *ZERO[1:]))
        action = Action.HOLD
    output = step(memory, measured, target, payload, params, action)
    assert not output.valid and output.torque == ZERO and output.memory.faulted
    measured, target, params = setup
    assert not step(output.memory, measured, target, 0., params).valid
    assert step(step(output.memory, None, None, None, params, Action.RESET).memory,
                measured, target, 0., params).valid


def test_independent_payload_mismatch_motion_recovers():
    result = fixture("independent_motion_mismatch", .25, .37, True)
    assert result["clipped_ticks"] == 0
    assert .01 < result["peak_tracking_mrad"] <= 5.
    assert result["final_tracking_mrad"] < .05
