"""Closed-loop gates; numeric thresholds [ASSUMED, requested].

Plant perturbations [ASSUMED]. Measured outcomes [COMPUTED].
"""
import numpy as np
import pytest

from a2.sim import Plant, simulate


@pytest.mark.parametrize("scale,friction,gate", [
    (1., False, 2.), (.8, True, 5.), (1.2, True, 5.)])
def test_cartesian_computed_torque_rms_gate(trajectories, scale, friction, gate):
    result, _ = simulate(trajectories["line"], "ct", Plant(scale, friction))
    assert result["completed"]
    assert result["final_mode"] == "RUN"
    assert result["warning_count"] == 0
    assert result["rms_error_mm"] <= gate


@pytest.mark.parametrize("controller", ["ct", "pd"])
def test_pick_place_payload_and_no_nominal_saturation(trajectories, controller):
    trajectory = trajectories["cycle"]
    result, records = simulate(trajectory, controller, payload_kg=.5)
    assert result["completed"]
    assert result["warning_count"] == 0
    assert result["saturation_samples"] == 0
    assert result["endpoint_error_mm"] < 2.
    np.testing.assert_allclose(trajectory.q[0], trajectory.q[-1], atol=1e-13)
    assert [s.name for s in trajectory.segments] == [
        "home_to_above", "above_to_down", "pickup_dwell", "down_to_lift",
        "lift_to_place", "place_dwell", "place_to_home", "home_dwell"]
    for segment in trajectory.segments:
        index = next(i for i, r in reversed(list(enumerate(records))) if r["segment"] == segment.name)
        assert np.linalg.norm(records[index]["actual"] - trajectory.pose[index, :3]) < .005
