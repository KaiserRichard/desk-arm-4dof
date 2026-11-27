"""Frozen arm geometry with a visual cube and a point payload at the tool."""
from pathlib import Path

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
SCENE = Path(__file__).with_name("arm4_tabletop.xml")
HALF_CUBE = .013
HALF_TAG = .010
MARKER = HALF_TAG * np.array([[-1, -1, 0], [1, -1, 0], [1, 1, 0], [-1, 1, 0]])
CUBE_CORNERS = HALF_CUBE * np.array(list(np.ndindex(2, 2, 2))) * 2 - HALF_CUBE
TAG_NAMES = ("tag_red", "tag_green", "tag_blue", "tag_magenta")
TAG_COLORS = np.array([[255, 0, 0], [0, 255, 0], [0, 0, 255], [255, 0, 255]], dtype=np.uint8)


def transform(position, rotation):
    matrix = np.eye(4)
    matrix[:3, :3] = rotation
    matrix[:3, 3] = position
    return matrix


def apply(matrix, points):
    return points @ matrix[:3, :3].T + matrix[:3, 3]


class Scene:
    def __init__(self, contact=False):
        self.contact = contact
        scene_path = SCENE.with_name("arm4_tabletop_contact.xml") if contact else SCENE
        self.model = mujoco.MjModel.from_xml_path(str(scene_path))
        self.data = mujoco.MjData(self.model)
        self.cube_body = self.model.body("cube").id
        if contact:
            self.cube_joint = self.model.joint("cube_free").id
            self.cube_qposadr = int(self.model.jnt_qposadr[self.cube_joint])
            self.cube_eq = self.model.equality("cube_grasp").id
            self.cube_nominal_mass = float(self.model.body_mass[self.cube_body])
            self.cube_nominal_inertia = self.model.body_inertia[self.cube_body].copy()
        else:
            self.cube_mocap = self.model.body_mocapid[self.cube_body]
        self.payload_body = self.model.body("payload").id
        self.tool_site = self.model.site("tool").id
        self.camera_id = self.model.camera("rgbd").id
        names = ("yaw_turret", "upper_arm", "forearm", "gripper")
        bodies = [self.model.body(name).id for name in names]
        self.moving = np.flatnonzero(np.isin(self.model.geom_bodyid, bodies))
        self.bounds = self.model.geom_size[self.moving].copy()
        cylinders = self.model.geom_type[self.moving] == mujoco.mjtGeom.mjGEOM_CYLINDER
        self.bounds[cylinders] = self.bounds[cylinders][:, [0, 0, 1]]
        finger = self.model.geom("finger_left")
        self.half_gap = float(finger.pos[1] - finger.size[1])
        mujoco.mj_forward(self.model, self.data)

    @property
    def camera_pose(self):
        axes = self.data.cam_xmat[self.camera_id].reshape(3, 3) @ np.diag([1, -1, -1])
        return transform(self.data.cam_xpos[self.camera_id], axes)

    @property
    def arm_q(self):
        return self.data.qpos[:4]

    @property
    def arm_qd(self):
        return self.data.qvel[:4]

    @property
    def tool_pose(self):
        return transform(self.data.site_xpos[self.tool_site], self.data.site_xmat[self.tool_site].reshape(3, 3))

    @property
    def gripper_pose(self):
        body = self.model.body("gripper").id
        return transform(self.data.xpos[body], self.data.xmat[body].reshape(3, 3))

    @property
    def cube_pose(self):
        return transform(self.data.xpos[self.cube_body], self.data.xmat[self.cube_body].reshape(3, 3))

    def configure(self, joints, cube):
        if self.contact:
            self.data.qpos[:4] = joints
            self.data.qvel[:4] = 0
        else:
            self.data.qpos[:] = joints
            self.data.qvel[:] = 0
        self.set_cube(cube)
        mujoco.mj_forward(self.model, self.data)

    def set_cube(self, pose):
        if self.contact:
            adr = self.cube_qposadr
            self.data.qpos[adr:adr + 3] = pose[:3, 3]
            self.data.qpos[adr + 3:adr + 7] = Rotation.from_matrix(pose[:3, :3]).as_quat(scalar_first=True)
        else:
            self.data.mocap_pos[self.cube_mocap] = pose[:3, 3]
            self.data.mocap_quat[self.cube_mocap] = Rotation.from_matrix(
                pose[:3, :3]).as_quat(scalar_first=True)

    def set_payload(self, mass):
        state = np.empty(mujoco.mj_stateSize(self.model, mujoco.mjtState.mjSTATE_INTEGRATION))
        mujoco.mj_getState(self.model, self.data, state, mujoco.mjtState.mjSTATE_INTEGRATION)
        self.model.body_mass[self.payload_body] = mass
        mujoco.mj_setConst(self.model, self.data)
        mujoco.mj_setState(self.model, self.data, state, mujoco.mjtState.mjSTATE_INTEGRATION)
        mujoco.mj_forward(self.model, self.data)

    def set_cube_inertial(self, mass, com=(0., 0., 0.)):
        """Set the free cube's plant mass and center of mass before a trial."""
        if not self.contact:
            raise RuntimeError("cube inertials are available only in the contact-capable scene")
        if mass <= 0:
            raise ValueError("a free cube needs positive mass")
        state = np.empty(mujoco.mj_stateSize(self.model, mujoco.mjtState.mjSTATE_INTEGRATION))
        mujoco.mj_getState(self.model, self.data, state, mujoco.mjtState.mjSTATE_INTEGRATION)
        self.model.body_mass[self.cube_body] = mass
        self.model.body_inertia[self.cube_body] = self.cube_nominal_inertia * (mass / self.cube_nominal_mass)
        if any(com):
            self.model.body_sameframe[self.cube_body] = mujoco.mjtSameFrame.mjSAMEFRAME_NONE
        self.model.body_ipos[self.cube_body] = com
        mujoco.mj_setConst(self.model, self.data)
        mujoco.mj_setState(self.model, self.data, state, mujoco.mjtState.mjSTATE_INTEGRATION)
        mujoco.mj_forward(self.model, self.data)

    def clearance(self):
        """Exact minimum corner height of each moving geom's local bounding box."""
        z_axes = self.data.geom_xmat[self.moving, 6:9]
        return float(np.min(self.data.geom_xpos[self.moving, 2] - np.einsum("ij,ij->i", abs(z_axes), self.bounds)))
