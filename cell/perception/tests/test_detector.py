from dataclasses import replace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from arm4_perception.camera_sim import Camera, Noise
from arm4_perception.detector import NoDetection, detect
from arm4_perception.grasp_planner import PARK, positive_ik
from arm4_perception.scene import HALF_CUBE, MARKER, Scene, apply, transform


@pytest.fixture
def configured_scene():
    scene = Scene()
    cube = transform([.24, .086, HALF_CUBE], Rotation.from_euler("z", 45, degrees=True).as_matrix())
    scene.configure(positive_ik(PARK), cube)
    return scene


def test_pnp_recovers_noiseless_subpixel_pose(configured_scene):
    scene = configured_scene
    with Camera(scene, "numpy") as camera:
        frame = camera.capture(np.random.default_rng(63), Noise(pixel_sigma=0., depth_noise=False))
        assert frame.corners is not None
        base_to_camera = np.linalg.inv(scene.camera_pose)
        top = MARKER + [0., 0., HALF_CUBE]
        exact = camera.intrinsics.project(apply(base_to_camera @ scene.cube_pose, top))
        assert np.max(abs(frame.corners - exact)) < .75
        found = detect([replace(frame, corners=exact)], camera.intrinsics)
    assert np.allclose(found.T_cam_obj, base_to_camera @ scene.cube_pose, atol=3e-6)
    assert found.depth_samples >= 35


@pytest.mark.parametrize("fault", ["miss", "partial", "spike", "depth_bias"])
def test_faults_are_rejected_before_pose_fusion(configured_scene, fault):
    with Camera(configured_scene, "numpy") as camera:
        rng = np.random.default_rng(11)
        good = camera.capture(rng)
        bad = camera.capture(rng, fault=fault)
        assert detect([good], camera.intrinsics).depth_samples > 0
        with pytest.raises(NoDetection):
            detect([good, bad, good], camera.intrinsics)
