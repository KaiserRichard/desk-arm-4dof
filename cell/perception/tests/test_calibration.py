import numpy as np

from arm4_perception.calibration import calibration_samples, evaluate
from arm4_perception.camera_sim import Intrinsics
from arm4_perception.scene import Scene


def test_projection_round_trip():
    intrinsics = Intrinsics()
    points = np.array([[0., 0., .674], [.2, -.1, .52], [-.1, .2, .7]])
    assert np.allclose(intrinsics.unproject(intrinsics.project(points), points[:, 2]), points, atol=1e-15)


def test_visible_hand_eye_calibration_and_leave_one_out():
    scene, intrinsics = Scene(), Intrinsics()
    samples = calibration_samples(scene, intrinsics)
    assert len(samples) == 20
    assert min(sample.view_cosine for sample in samples) > .3
    assert min(sample.clearance for sample in samples) > .005
    ideal = evaluate(samples, intrinsics, scene.camera_pose, 0.)
    assert np.allclose(ideal["T_base_cam"], scene.camera_pose, atol=1e-10)
    assert ideal["loo_rmse_px"] < 1e-9
    noisy = evaluate(samples, intrinsics, scene.camera_pose, .5)
    assert noisy["translation_mm"] <= 2.
    assert noisy["rotation_deg"] <= .5
    assert noisy["reprojection_rmse_px"] <= 1.
    assert len(noisy["loo_per_pose_rmse_px"]) == len(samples)
