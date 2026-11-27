"""Independent geometry, finite-difference and MuJoCo kinematics checks."""

import math

import mujoco
import numpy as np
import pytest

from arm4.kin import fk, ik, jacobian
from arm4.model import JOINT_NAMES, LENGTHS, LIMITS, SHOULDER_HEIGHT, load_model


def states(seed=11025, count=300):
    bounds = np.asarray(LIMITS)
    return np.random.default_rng(seed).uniform(bounds[:, 0], bounds[:, 1],
                                               size=(count, 4))


def test_fk_ik_workspace_roundtrip():
    limits = np.asarray(LIMITS)
    for q in states(count=1000):
        pose = fk(q)
        candidates = ik(pose)
        assert len(candidates) >= 1
        assert np.all(candidates >= limits[:, 0] - 1e-10)
        assert np.all(candidates <= limits[:, 1] + 1e-10)
        for solution in candidates:
            np.testing.assert_allclose(fk(solution), pose, atol=2e-12, rtol=0)


def test_ik_both_elbows_and_signed_radius():
    pose = fk([0.3, 0.2, 0.6, -0.4])
    result = ik(pose)
    assert np.any(result[:, 2] > 0)
    assert np.any(result[:, 2] < 0)
    # The entire chain points back across the yaw axis.
    q = np.array([0.7, 1.6, 1.5, -0.4])
    assert np.dot(LENGTHS, np.cos(np.cumsum(q[1:]))) < 0
    result = ik(fk(q))
    assert np.any(np.linalg.norm(result - q, axis=1) < 1e-11)


@pytest.mark.parametrize("q", [
    [0, 0, 0, 0], [math.pi, 0, 0, 0], [-math.pi, 0, 0, 0],
    [0.4, math.pi / 2, 0, 0], [0.2, math.pi / 2, 1e-10, 0],
    [0.0, -math.pi / 2, -math.pi / 2, math.pi / 2],
    [0.2, math.radians(100), math.radians(135), math.radians(120)],
    [0.2, -math.pi / 2, math.radians(-135), math.radians(-120)],
])
def test_singular_boundaries_and_unwrapped_pitch(q):
    for solution in ik(fk(q)):
        np.testing.assert_allclose(fk(solution), fk(q), atol=2e-11, rtol=0)


def test_exact_yaw_axis_target():
    pose = np.array([0., 0., SHOULDER_HEIGHT + sum(LENGTHS), math.pi / 2])
    for solution in ik(pose):
        np.testing.assert_allclose(fk(solution), pose, atol=2e-12, rtol=0)


def test_ik_limits_can_be_disabled():
    pose = fk([0.1, 0.2, 0.4, 12.0])
    with pytest.raises(ValueError, match="unreachable"):
        ik(pose)
    np.testing.assert_allclose(fk(ik(pose, check_limits=False)[0]), pose,
                               atol=2e-12, rtol=0)


@pytest.mark.parametrize("pose", [[2, 0, 0, 0], [0, 0, 0.1, 0],
                                  [np.nan, 0, 0, 0], [0, 0, 0]])
def test_ik_rejects_unreachable_or_invalid(pose):
    with pytest.raises(ValueError):
        ik(pose)


def test_jacobian_finite_difference():
    delta = 1e-6
    for q in states(count=100):
        fd = np.column_stack([(fk(q + np.eye(4)[j] * delta)
                               - fk(q - np.eye(4)[j] * delta)) / (2 * delta)
                              for j in range(4)])
        np.testing.assert_allclose(jacobian(q), fd, atol=1e-9, rtol=0)


def test_fk_and_jacobian_match_mujoco():
    model = load_model()
    data = mujoco.MjData(model)
    site = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "tool")
    addresses = [model.jnt_qposadr[mujoco.mj_name2id(
        model, mujoco.mjtObj.mjOBJ_JOINT, name)] for name in JOINT_NAMES]
    jac_position = np.zeros((3, model.nv))
    jac_rotation = np.zeros((3, model.nv))
    for q in states(count=500):
        data.qpos[addresses] = q
        mujoco.mj_forward(model, data)
        np.testing.assert_allclose(fk(q)[:3], data.site_xpos[site], atol=1e-9, rtol=0)
        mujoco.mj_jacSite(model, data, jac_position, jac_rotation, site)
        np.testing.assert_allclose(jacobian(q)[:3], jac_position,
                                   atol=1e-12, rtol=0)
        # Tool's local X axis is [cos(yaw)cos(phi),sin(yaw)cos(phi),sin(phi)].
        phi = q[1:].sum()
        tool_x = [math.cos(q[0]) * math.cos(phi),
                  math.sin(q[0]) * math.cos(phi), math.sin(phi)]
        np.testing.assert_allclose(data.site_xmat[site].reshape(3, 3)[:, 0],
                                   tool_x, atol=1e-12, rtol=0)


@pytest.mark.parametrize("function", [fk, jacobian])
@pytest.mark.parametrize("q", [[1, 2], [0, 1, 2, np.inf]])
def test_forward_functions_validate_inputs(function, q):
    with pytest.raises(ValueError):
        function(q)
