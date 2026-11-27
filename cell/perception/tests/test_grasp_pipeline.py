import mujoco
import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from a2.control import Reference
from arm4.kin import fk, ik
from arm4_perception.camera_sim import Camera
from arm4_perception.eval_grasp import benchmark, calibrated, metrics, safe_hold, tracking_audit
from arm4_perception.grasp_planner import (DWELL, PARK, GraspMode, controller, hold_reference,
                                          positive_ik, step, synthesize)
from arm4_perception.scene import CUBE_CORNERS, HALF_CUBE, Scene, apply, transform


def test_top_down_ik_and_all_corner_clearance_at_worst_yaw():
    scene = Scene()
    cube = transform([.25, 0., HALF_CUBE], Rotation.from_euler("z", 45, degrees=True).as_matrix())
    plan = synthesize(cube, controller())
    grasp = plan.q[plan.attach_index]
    assert grasp[2] < 0
    assert np.any(np.all(np.isclose(ik(fk(grasp)), grasp), axis=1))
    assert np.allclose(fk(grasp), [.25, 0., HALF_CUBE, -np.pi / 2])
    scene.configure(grasp, cube)
    in_tool = apply(np.linalg.inv(scene.tool_pose) @ cube, CUBE_CORNERS)
    assert scene.half_gap - max(abs(in_tool[:, 1])) == pytest.approx(plan.minimum_finger_gap)
    signs = np.array(list(np.ndindex(2, 2, 2))) * 2 - 1
    explicit = min((signs * bound @ scene.data.geom_xmat[index].reshape(3, 3).T
                    + scene.data.geom_xpos[index])[:, 2].min() for index, bound in zip(scene.moving, scene.bounds))
    assert explicit == pytest.approx(scene.clearance())
    assert plan.minimum_clearance >= .005
    assert plan.minimum_transit_z >= .080
    assert plan.minimum_sigma > .02
    for switch in (plan.attach_index, plan.release_index):
        count = round(DWELL / scene.model.opt.timestep)
        assert np.all(plan.qd[switch - count + 1:switch + 1] == 0)
    assert not scene.model.opt.disableflags & mujoco.mjtDisableBit.mjDSBL_CONSTRAINT


def test_missing_and_invalid_references_latch_hold():
    params, scene = controller(), Scene()
    park = positive_ik(PARK)
    hold = hold_reference(park)
    scene.configure(park, transform([.25, 0, HALF_CUBE], np.eye(3)))
    bad = Reference((np.nan, *park[1:]), hold.qd, hold.qdd)
    outside = Reference((4., *park[1:]), hold.qd, hold.qdd)
    for ref in (None, bad, outside):
        assert step(GraspMode.READY, hold, ref, params.limits, True).mode == GraspMode.HOLD
    assert step(GraspMode.HOLD, hold, hold, params.limits, True).mode == GraspMode.HOLD
    assert step(GraspMode.READY, hold, hold, params.limits, False).reference is None
    result = safe_hold(scene, params, "missing detection")
    assert result["mode"] == "HOLD"
    assert result["hold_samples"] > 0 and result["unsafe_commands"] == 0
    assert result["hold_clearance_mm"] > 0 and result["payload_switches"] == 0


def test_seeded_closed_loop_benchmark_is_reproducible():
    estimate = np.asarray(calibrated()["noisy"]["T_base_cam"])
    with Camera(Scene(), "numpy") as camera:
        first = benchmark(camera, estimate, count=1)
        second = benchmark(camera, estimate, count=1)
    assert first == second
    stats = metrics(*first)
    assert stats["placed"] == 1
    assert stats["limits"] == 0
    assert np.isfinite(stats["tracking_max_mrad"])
    assert first[1][0]["peak_tracking_joint"] is not None
    assert stats["holds"] == stats["faults"]
    assert stats["unsafe"] == 0
    assert first[1][0]["payload_switches"] == 2


def test_fixed_reference_audit_isolates_payload_mismatch():
    unloaded, light, matched = tracking_audit()["cases"]
    assert unloaded["peak_terminal_tracking_mrad"] > light["peak_terminal_tracking_mrad"]
    assert light["peak_terminal_tracking_mrad"] > matched["peak_terminal_tracking_mrad"]
    assert matched["peak_terminal_tracking_mrad"] < .01
    assert unloaded["terminal_speed_rad_s"] < .001
