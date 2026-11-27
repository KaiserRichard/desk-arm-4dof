"""Dynamics checks independent of the peak aggregation implementation."""
import mujoco
import numpy as np
import pytest

from arm4.model import JOINT_NAMES, LENGTHS, LIMITS, load_model
from arm4.sizing import MOVES, PAYLOADS, inverse, move_peak, quintic, static_peak


def test_quintic_endpoints_limits_and_analytic_speed():
    for move in MOVES:
        for t, endpoint in ((0, move.start), (move.duration_s, move.end)):
            q, qd, qdd = quintic(move, t)
            np.testing.assert_allclose(q, endpoint, atol=1e-14)
            np.testing.assert_allclose(qd, 0, atol=1e-14)
            np.testing.assert_allclose(qdd, 0, atol=1e-14)
        for t in np.linspace(0, move.duration_s, 101):
            q, _, _ = quintic(move, t)
            assert np.all(q >= LIMITS[:, 0]-1e-14)
            assert np.all(q <= LIMITS[:, 1]+1e-14)
        np.testing.assert_allclose(np.abs(quintic(move, move.duration_s/2)[1]),
            1.875*np.abs(move.end-move.start)/move.duration_s, atol=1e-14)


@pytest.mark.parametrize("payload", PAYLOADS)
def test_global_static_bound_and_payload_lever(payload):
    model = load_model(payload_kg=payload)
    base = static_peak(load_model(payload_kg=0))
    bound = static_peak(model)
    g = -model.opt.gravity[2]
    l1, l2, lt = LENGTHS
    np.testing.assert_allclose(bound-base, payload*g*np.array([0, l1+l2+lt, l2+lt, lt]), atol=1e-12)
    data = mujoco.MjData(model)
    rng = np.random.default_rng(171)
    for q in rng.uniform(LIMITS[:, 0], LIMITS[:, 1], (100, 4)):
        torque = inverse(model, data, q)
        assert np.all(np.abs(torque) <= bound+1e-12)


def test_inverse_then_forward_recovers_acceleration():
    model = load_model(payload_kg=0.5)
    data = mujoco.MjData(model)
    rng = np.random.default_rng(172)
    for _ in range(25):
        q = rng.uniform(LIMITS[:, 0]+0.01, LIMITS[:, 1]-0.01)
        qd, qdd = rng.uniform(-3, 3, (2, 4))
        tau = inverse(model, data, q, qd, qdd)
        data.qfrc_applied[:] = tau
        data.ctrl[:] = 0
        mujoco.mj_forward(model, data)
        np.testing.assert_allclose(data.qacc, qdd, atol=1e-10, rtol=1e-10)


def test_armature_contribution_counted_once():
    with_rotor, without = load_model(), load_model(armature_scale=0)
    a, b = mujoco.MjData(with_rotor), mujoco.MjData(without)
    q, qd, qdd = quintic(MOVES[-2], 0.2)
    delta = inverse(with_rotor, a, q, qd, qdd)-inverse(without, b, q, qd, qdd)
    np.testing.assert_allclose(delta, with_rotor.dof_armature*qdd, atol=1e-12)


def test_peak_refinement_stability_and_reported_witness():
    model = load_model(payload_kg=1.0)
    data = mujoco.MjData(model)
    for move in (MOVES[0], MOVES[-2]):
        coarse, fine = move_peak(model, move, 101), move_peak(model, move, 201)
        np.testing.assert_allclose(coarse[0], fine[0], atol=1e-5, rtol=0)
        for j in range(len(JOINT_NAMES)):
            witness = abs(inverse(model, data, *quintic(move, fine[1][j]))[j])
            assert witness == pytest.approx(fine[0][j], abs=1e-10)
