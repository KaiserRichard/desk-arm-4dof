"""Numerical verification settings [ASSUMED]; all measured errors [COMPUTED]."""
from dataclasses import replace

import numpy as np
import pytest

from a2.control import parameters
from a2.trajectory import (DT, joint_segment, make_cycle, make_line, nearest,
                           progress, retime, sampled_metrics)
from arm4.kin import fk


@pytest.fixture(scope="session")
def trajectories():
    params = parameters()
    return {name: factory(params.dynamics, params.limits)
            for name, factory in (("line", make_line), ("cycle", make_cycle))}


def test_quintic_rest_endpoints_and_exact_derivatives():
    a, b = np.array([0., .8, -1., .2]), np.array([.3, 1., -.7, -.3])
    segment = joint_segment("test", a, b, 1.)
    for t, endpoint in ((0., a), (1., b)):
        ref = segment.sample(t)
        np.testing.assert_allclose(ref.q, endpoint, atol=1e-14)
        np.testing.assert_allclose(ref.qd, 0., atol=1e-14)
        np.testing.assert_allclose(ref.qdd, 0., atol=1e-14)
    t, h = .37, 1e-5
    left, mid, right = [segment.sample(v) for v in (t-h, t, t+h)]
    np.testing.assert_allclose((np.array(right.q)-left.q)/(2*h), mid.qd, atol=1e-8)
    np.testing.assert_allclose((np.array(right.qd)-left.qd)/(2*h), mid.qdd, atol=1e-8)


def test_trajectory_limits_and_all_control_ticks(trajectories):
    params = parameters()
    box = np.asarray(params.limits.position)
    for trajectory in trajectories.values():
        np.testing.assert_allclose(np.diff(trajectory.time), DT, atol=1e-14)
        assert np.all(trajectory.q >= box[:, 0])
        assert np.all(trajectory.q <= box[:, 1])
        assert np.all(np.abs(trajectory.qd) <= params.limits.velocity)
        assert np.all(np.abs(trajectory.qdd) <= params.limits.acceleration)
        torques = np.array([params.dynamics.inverse(*values)
                           for values in zip(trajectory.q, trajectory.qd, trajectory.qdd)])
        assert np.all(np.abs(torques) <= params.limits.torque)
        assert max(trajectory.certification.values()) <= .8


def test_cartesian_path_is_exact_line_and_ik_derivatives(trajectories):
    trajectory = trajectories["line"]
    segment = trajectory.segments[0]
    start, delta = np.array(segment.start), np.array(segment.end) - segment.start
    for t in np.linspace(.01, segment.duration-.01, 31):
        ref = segment.sample(t)
        s, _, _ = progress(t/segment.duration, segment.duration)
        np.testing.assert_allclose(fk(ref.q), start+s*delta, atol=1e-12)
        h = 1e-5
        left, right = segment.sample(t-h), segment.sample(t+h)
        np.testing.assert_allclose((np.array(right.q)-left.q)/(2*h), ref.qd, atol=1e-7)
        np.testing.assert_allclose((np.array(right.qd)-left.qd)/(2*h), ref.qdd, atol=1e-6)


def test_unreachable_and_singular_cartesian_paths_rejected(trajectories):
    segment = trajectories["line"].segments[0]
    with pytest.raises(ValueError, match="unreachable"):
        replace(segment, end=(2., 0., 0., 0.)).sample(segment.duration)
    with pytest.raises(ValueError, match="singularity"):
        replace(segment, start=(.43, 0., .1, 0.)).sample(0.)


def test_retime_rejects_static_torque_infeasibility():
    params = parameters()
    limits = replace(params.limits, torque=(.0001,)*4)
    q = (0., .5, -.8, .3)
    with pytest.raises(ValueError, match="cannot meet"):
        retime(joint_segment("infeasible", q, q, .01), params.dynamics, limits)


@pytest.mark.parametrize("kind", ["joint", "line"])
def test_short_request_is_stretched_successfully(trajectories, kind):
    params = parameters()
    if kind == "joint":
        request = joint_segment("fast", (0., .8, -1., .2), (.5, .5, -.5, 0.), .01)
    else:
        request = replace(trajectories["line"].segments[0], duration=.01)
    segment, certificate = retime(request, params.dynamics, params.limits)
    assert segment.duration > request.duration
    assert max(certificate.values()) <= .8
    # Offset-grid independent verification, denser than the command period.
    metrics = sampled_metrics(segment, params.dynamics, params.limits, DT / 3)
    assert max(metrics.values()) <= .8
    np.testing.assert_allclose(segment.sample(0.).qd, 0., atol=1e-12)
    np.testing.assert_allclose(segment.sample(segment.duration).qdd, 0., atol=1e-12)
