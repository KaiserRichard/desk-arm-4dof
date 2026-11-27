import numpy as np
import mujoco

from arm4_perception.grasp_planner import positive_ik
from arm4_perception.payload_interlock import Edge, Load, Request, Status
from arm4_perception.payload_sim import Plant, SyntheticActuator
from arm4_perception.scene import CUBE_CORNERS, Scene, apply, transform


def test_attached_cube_weld_preserves_transform_and_plant_inertia():
    center = (.22, .03, .013)
    cube = transform(center, np.eye(3))

    def attach(offset):
        scene = Scene(contact=True)
        scene.configure(positive_ik(center), cube)
        scene.set_cube_inertial(.5, offset)
        actuator = SyntheticActuator(scene, Plant(.5, offset))
        result = actuator.commit(Request(1, 100, Edge.ATTACH, Load.HEAVY), 101, 0.)
        assert result.status is Status.COMMITTED
        body = scene.cube_body
        actual = scene.data.xmat[body].reshape(3, 3).T @ (scene.data.xipos[body] - scene.data.xpos[body])
        assert np.allclose(actual, offset, rtol=0., atol=1e-12)
        relative = np.linalg.inv(scene.gripper_pose) @ scene.cube_pose
        mujoco.mj_step(scene.model, scene.data)
        assert scene.data.eq_active[scene.cube_eq]
        assert np.allclose(scene.cube_pose, scene.gripper_pose @ relative, atol=2e-4)
        clearance = np.min(apply(scene.cube_pose, CUBE_CORNERS)[:, 2])
        assert clearance >= -1e-9
        bias = scene.data.qfrc_bias[:4].copy()
        result = actuator.commit(Request(2, 200, Edge.RELEASE, Load.UNLOADED), 201, 0.)
        assert result.status is Status.COMMITTED and actuator.mass == 0.
        return bias

    assert np.linalg.norm(attach((.001, .003, .002)) - attach((0., 0., 0.))) > 1e-10
