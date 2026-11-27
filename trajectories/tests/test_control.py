"""New numeric test tolerances, seeds, sample counts [ASSUMED].

Expected dynamics/kinematic quantities [COMPUTED]; copied model data [FROM FILE].
These tests compare independent formulations rather than echoing mj_inverse.
"""
from dataclasses import replace

import mujoco
import numpy as np
import pytest

from a2.control import (Mode, Reference, State, parameters, raw_torque,
                        safety_transition, step)
from a2.dynamics import Dynamics
from a2.trajectory import jacobian_dot
from arm4.kin import jacobian
from arm4.model import LIMITS, load_model
from arm4.sizing import inverse


@pytest.mark.parametrize("payload", [0., .5, 1.])
def test_independent_inverse_dynamics_against_mujoco(payload):
    model = load_model(payload)
    data = mujoco.MjData(model)
    dynamics = Dynamics.from_model(payload)
    rng = np.random.default_rng(2611)
    for _ in range(150):
        q = rng.uniform(LIMITS[:, 0], LIMITS[:, 1])
        qd, qdd = rng.uniform(-12, 12, (2, 4))
        expected = inverse(model, data, q, qd, qdd)
        np.testing.assert_allclose(dynamics.inverse(q, qd, qdd), expected, atol=1e-10, rtol=1e-12)


def test_analytic_jacobian_dot():
    q, qd = np.array([.3, .8, -1.2, .4]), np.array([.4, -.2, .1, .3])
    eps = 1e-6
    fd = (jacobian(q + eps * qd) - jacobian(q - eps * qd)) / (2 * eps)
    np.testing.assert_allclose(jacobian_dot(q, qd), fd, atol=1e-10, rtol=0)


@pytest.mark.parametrize("kind", ["joint", "velocity", "nan"])
def test_safety_fault_latches_and_stops_same_sample(kind):
    params = parameters()
    good = State((0., .5, -.8, .3), (0.,) * 4)
    q, qd = np.array(good.q), np.array(good.qd)
    if kind == "joint":
        q[1] = LIMITS[1, 1] + .001
    elif kind == "velocity":
        qd[0] = params.limits.velocity[0] + .001
    else:
        q[0] = np.nan
    bad = State(tuple(q), tuple(qd), Mode.RUN)
    ref = Reference(good.q, good.qd, good.qd)
    assert safety_transition(Mode.RUN, bad, params.limits) == Mode.FAULT
    np.testing.assert_array_equal(step(bad, ref, params), np.zeros(4))
    assert safety_transition(Mode.FAULT, good, params.limits, "start") == Mode.FAULT
    assert safety_transition(Mode.FAULT, bad, params.limits, "reset") == Mode.FAULT
    assert safety_transition(Mode.FAULT, good, params.limits, "reset") == Mode.IDLE


def test_arming_requires_separate_start_and_idle_armed_inhibit_torque():
    params = parameters()
    state = State((0., .5, -.8, .3), (0.,) * 4)
    ref = Reference(state.q, state.qd, state.qd)
    assert safety_transition(Mode.IDLE, state, params.limits, "start") == Mode.IDLE
    assert safety_transition(Mode.IDLE, state, params.limits, "arm") == Mode.ARMED
    assert safety_transition(Mode.ARMED, state, params.limits, "start") == Mode.RUN
    for mode in (Mode.IDLE, Mode.ARMED, Mode.FAULT):
        np.testing.assert_array_equal(step(replace(state, mode=mode), ref, params), np.zeros(4))
    assert safety_transition(Mode.RUN, state, params.limits, "disarm") == Mode.IDLE


@pytest.mark.parametrize("controller", ["ct", "pd"])
def test_pure_function_and_saturation(controller):
    params = parameters(controller)
    state = State((0., .5, -.8, .3), (0.,) * 4, Mode.RUN)
    ref = Reference((2., -1., 1.5, -.5), (0.,) * 4, (0.,) * 4)
    before = repr((state, ref, params))
    a, b = step(state, ref, params), step(state, ref, params)
    np.testing.assert_array_equal(a, b)
    assert repr((state, ref, params)) == before
    assert np.any(np.abs(raw_torque(state, ref, params)) > params.limits.torque)
    assert np.all(np.abs(a) <= params.limits.torque)


def test_invalid_reference_fails_closed():
    params = parameters()
    state = State((0., .5, -.8, .3), (0.,) * 4, Mode.RUN)
    for ref in (Reference((float("nan"),) * 4, state.qd, state.qd),
                Reference(state.q, state.qd, (1e6,) * 4)):
        np.testing.assert_array_equal(step(state, ref, params), np.zeros(4))
