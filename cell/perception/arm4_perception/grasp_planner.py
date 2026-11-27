"""Certified positive-radius elbow-up trajectories and a pure command interlock."""
import csv
from dataclasses import dataclass
from enum import Enum

import mujoco
import numpy as np

from arm4.kin import fk, ik, jacobian
from arm4.model import JOINT_NAMES, LIMITS
from arm4.sizing import MOVES
from a2.control import Mode, Params, Reference, State, parameters, reference_violation, violation
from a2.dynamics import Dynamics
from a2.limits import Limits
from a2.trajectory import DT, joint_segment, line_segment, progress
from .scene import HALF_CUBE, ROOT, Scene

PITCH = -np.pi / 2
TRANSIT_Z = .105
MIN_CLEARANCE = .005
MIN_SIGMA = .02
DWELL = .050
PLACE = np.array([.245, -.070, HALF_CUBE])
PARK = np.array([-.060, -.190, .120])


def controller():
    """Stage 2 CT; recover its unstaged limits CSV from the canonical A1 copy."""
    try:
        return parameters("ct", .5)
    except FileNotFoundError as error:
        if not str(error.filename).endswith("inputs/a1/results/torque_summary.csv"):
            raise
    with (ROOT / "ref/arm_a1/arm4/results/torque_summary.csv").open() as stream:
        rows = {row["joint"]: row for row in csv.DictReader(stream) if float(row["payload_kg"]) == 1.}
    torque = [float(rows[name]["design_1p5_Nm"]) for name in JOINT_NAMES]
    torque[2:] = [1.67 * 10 * .80, 1.67 * 8 * .80]
    speed = tuple(float(rows[name]["peak_speed_rad_s"]) for name in JOINT_NAMES)
    acceleration = np.max([(10 / np.sqrt(3)) * abs(move.end - move.start) / move.duration_s**2
                           for move in MOVES], axis=0)
    limits = Limits(tuple(map(tuple, LIMITS)), speed, tuple(acceleration), tuple(torque))
    return Params(Dynamics.from_model(.5), limits, "ct", (2500.,) * 4, (100.,) * 4)


class GraspMode(str, Enum):
    READY = "READY"
    EXECUTE = "EXECUTE"
    HOLD = "HOLD"


@dataclass(frozen=True)
class Decision:
    mode: GraspMode
    reference: Reference | None


def hold_reference(joints):
    return Reference(tuple(joints), (0.,) * 4, (0.,) * 4)


def step(mode, hold, requested, limits, clear):
    """Latch HOLD on missing or unsafe requests. Never emit an invalid reference."""
    if (mode != GraspMode.HOLD and clear and requested is not None
            and not reference_violation(requested, limits)):
        return Decision(GraspMode.EXECUTE, requested)
    safe_hold = hold if clear and not reference_violation(hold, limits) else None
    return Decision(GraspMode.HOLD, safe_hold)


def positive_ik(xyz):
    yaw = np.arctan2(xyz[1], xyz[0])
    for candidate in ik([*xyz, PITCH]):
        if candidate[2] < 0 and abs(candidate[0] - yaw) < 1e-8:
            return candidate
    raise ValueError("no positive-radius elbow-up IK")


@dataclass(frozen=True)
class Plan:
    q: np.ndarray
    qd: np.ndarray
    qdd: np.ndarray
    labels: tuple
    attach_index: int
    release_index: int
    minimum_clearance: float
    minimum_sigma: float
    minimum_finger_gap: float
    minimum_transit_z: float

    def reference(self, index):
        return Reference(tuple(self.q[index]), tuple(self.qd[index]), tuple(self.qdd[index]))


def _certify(scene, q, labels):
    minimum_clearance, minimum_sigma, transit_height = np.inf, np.inf, np.inf
    for joints, label in zip(q, labels):
        scene.data.qpos[:] = joints
        mujoco.mj_kinematics(scene.model, scene.data)
        minimum_clearance = min(minimum_clearance, scene.clearance())
        minimum_sigma = min(minimum_sigma, np.linalg.svd(jacobian(joints), compute_uv=False)[-1])
        if label in ("pre_grasp", "pre_place"):
            transit_height = min(transit_height, float(scene.data.site_xpos[scene.tool_site, 2]))
    if minimum_clearance < MIN_CLEARANCE or minimum_sigma <= MIN_SIGMA or transit_height < .080:
        raise ValueError("trajectory failed clearance or singularity certification")
    return minimum_clearance, minimum_sigma, transit_height


def synthesize(T_base_obj, params):
    """Plan from a scene-independent estimate; invalid inputs raise NO_GRASP upstream."""
    estimate = np.asarray(T_base_obj, dtype=float)
    if estimate.shape != (4, 4) or not np.isfinite(estimate).all():
        raise ValueError("missing or nonfinite pose")
    rotation, center = estimate[:3, :3], estimate[:3, 3]
    if (not np.allclose(estimate[3], [0, 0, 0, 1]) or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-5)
            or np.linalg.det(rotation) < 0 or rotation[2, 2] < .94):
        raise ValueError("invalid or tilted object pose")
    radius, yaw = np.linalg.norm(center[:2]), np.arctan2(center[1], center[0])
    if not (.155 <= radius <= .305 and abs(yaw) <= np.deg2rad(62) and abs(center[2] - HALF_CUBE) < .006):
        raise ValueError("object pose outside tabletop workspace")
    pick = np.array([*center[:2], HALF_CUBE])
    above_pick = np.array([*pick[:2], TRANSIT_Z])
    above_place = np.array([*PLACE[:2], TRANSIT_Z])
    home, pregrasp, grasp, preplace, place = map(positive_ik, (PARK, above_pick, pick, above_place, PLACE))
    segments = (joint_segment("pre_grasp", home, pregrasp, 1.25),
                line_segment("grasp", pregrasp, [*pick, PITCH], .65),
                joint_segment("grasp_dwell", grasp, grasp, DWELL),
                line_segment("lift", grasp, [*above_pick, PITCH], .65),
                joint_segment("pre_place", pregrasp, preplace, 1.25),
                line_segment("place", preplace, [*PLACE, PITCH], .65),
                joint_segment("place_dwell", place, place, DWELL),
                line_segment("retreat", place, [*above_place, PITCH], .65))
    q, qd, qdd, labels = [], [], [], []
    for index, segment in enumerate(segments):
        count = round(segment.duration / DT)
        time = np.linspace(0., segment.duration, count + 1)[bool(index):]
        if segment.kind == "joint":
            scalar, rate, acceleration = progress(time / segment.duration, segment.duration)
            delta = np.asarray(segment.end) - segment.start
            q.extend(segment.start + scalar[:, None] * delta)
            qd.extend(rate[:, None] * delta)
            qdd.extend(acceleration[:, None] * delta)
        else:
            for elapsed in time:
                ref = segment.sample(float(elapsed))
                q.append(ref.q)
                qd.append(ref.qd)
                qdd.append(ref.qdd)
        labels.extend([segment.name] * len(time))
    q, qd, qdd = (np.asarray(values) for values in (q, qd, qdd))
    box = np.asarray(params.limits.position)
    if (not np.isfinite([q, qd, qdd]).all() or np.any(q < box[:, 0]) or np.any(q > box[:, 1])
            or np.any(abs(qd) > params.limits.velocity) or np.any(abs(qdd) > params.limits.acceleration)
            or np.any(q[:, 2] >= 0)):
        raise ValueError("trajectory exceeds joint or derivative limits")
    scene = Scene()
    clearance, sigma, height = _certify(scene, q, labels)
    gap = scene.half_gap - np.sqrt(2) * HALF_CUBE
    if gap <= 0:
        raise ValueError("insufficient gripper gap for arbitrary cube yaw")
    attach = len(labels) - 1 - labels[::-1].index("grasp_dwell")
    release = len(labels) - 1 - labels[::-1].index("place_dwell")
    return Plan(q, qd, qdd, tuple(labels), attach, release, clearance, sigma, gap, height)
