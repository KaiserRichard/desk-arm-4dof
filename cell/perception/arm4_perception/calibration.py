"""Known tool-frame target, rigid alignment, and corner reprojection refinement."""
from dataclasses import dataclass

import mujoco
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from arm4.kin import ik
from .camera_sim import depth_sigma
from .scene import MARKER, apply, transform

CALIBRATION_SEED = 7129
POSE_COUNT = 20
TOOL_MARKER = transform([.004, .060, 0.], np.array([[0, 0, -1], [1, 0, 0], [0, -1, 0]]))


@dataclass(frozen=True)
class Sample:
    joints: np.ndarray
    base_points: np.ndarray
    pixels: np.ndarray
    depth: np.ndarray
    view_cosine: float
    clearance: float


def calibration_samples(scene, intrinsics):
    """Visit visible poses kinematically; cite clearance between poses as sampled."""
    rng = np.random.default_rng(CALIBRATION_SEED)
    scene.configure(np.zeros(scene.model.nq), transform([-.45, -.45, .013], np.eye(3)))
    camera = scene.camera_pose
    origin = camera[:3, 3]
    base_to_camera = np.linalg.inv(camera)
    geom_id = np.empty(1, dtype=np.int32)
    previous = scene.data.qpos.copy()
    samples = []
    for _ in range(800):
        radius = rng.uniform(.16, .30)
        height = rng.uniform(.06, .28)
        yaw = rng.uniform(-np.pi / 3, np.pi / 3)
        pitch = np.deg2rad(rng.uniform(-118, -52))
        try:
            options = ik([radius * np.cos(yaw), radius * np.sin(yaw), height, pitch])
        except ValueError:
            continue
        for joints in options:
            if joints[2] >= 0 or abs(joints[0] - yaw) > 1e-8:
                continue
            scene.data.qpos[:] = joints
            mujoco.mj_forward(scene.model, scene.data)
            base_marker = scene.tool_pose @ TOOL_MARKER
            center_ray = origin - base_marker[:3, 3]
            cosine = (center_ray @ base_marker[:3, 2]) / np.linalg.norm(center_ray)
            if cosine <= .3:
                continue
            points = apply(base_marker, MARKER)
            points_camera = apply(base_to_camera, points)
            pixels = intrinsics.project(points_camera)
            if (np.any(pixels < 2) or np.any(pixels >= [intrinsics.width - 2, intrinsics.height - 2])
                    or np.any(points_camera[:, 2] < intrinsics.near)
                    or np.any(points_camera[:, 2] > intrinsics.far)):
                continue
            rays = points - origin
            if any(0 <= mujoco.mj_ray(scene.model, scene.data, origin, ray, None, True, -1, geom_id) < 1
                   for ray in rays):
                continue
            clearance = np.inf
            count = int(np.ceil(np.max(abs(joints - previous)) / .01)) + 1
            for waypoint in np.linspace(previous, joints, count):
                scene.data.qpos[:] = waypoint
                mujoco.mj_kinematics(scene.model, scene.data)
                clearance = min(clearance, scene.clearance())
            if clearance < .005:
                continue
            samples.append(Sample(joints, points, pixels, points_camera[:, 2], float(cosine), clearance))
            previous = joints
            break
        if len(samples) == POSE_COUNT:
            return samples
    raise RuntimeError("not enough visible, table-clear calibration poses")


def kabsch(source, target):
    source_center, target_center = source.mean(axis=0), target.mean(axis=0)
    left, _, right = np.linalg.svd((source - source_center).T @ (target - target_center))
    correction = np.diag([1., 1., np.linalg.det(right.T @ left.T)])
    rotation = right.T @ correction @ left.T
    return transform(target_center - rotation @ source_center, rotation)


def fit(intrinsics, points, uv, depth):
    initial = kabsch(intrinsics.unproject(uv, depth), points)

    def residual(parameters):
        rotation = Rotation.from_rotvec(parameters[3:]).as_matrix()
        camera_points = (points - parameters[:3]) @ rotation
        return (intrinsics.project(camera_points) - uv).ravel()

    guess = np.r_[initial[:3, 3], Rotation.from_matrix(initial[:3, :3]).as_rotvec()]
    solved = least_squares(residual, guess, method="lm", x_scale="jac")
    if not solved.success or not np.isfinite(solved.x).all():
        raise ValueError("calibration refinement did not converge")
    return transform(solved.x[:3], Rotation.from_rotvec(solved.x[3:]).as_matrix())


def evaluate(samples, intrinsics, truth, pixel_sigma, seed=CALIBRATION_SEED):
    rng = np.random.default_rng(seed)
    points = np.array([sample.base_points for sample in samples])
    uv = np.array([sample.pixels for sample in samples])
    depth = np.array([sample.depth for sample in samples])
    if pixel_sigma:
        uv += rng.normal(0., pixel_sigma, uv.shape)
        depth += rng.normal(0., depth_sigma(depth))

    def solve(mask):
        return fit(intrinsics, points[mask].reshape(-1, 3), uv[mask].reshape(-1, 2), depth[mask].ravel())

    def errors(estimate, base_points, pixels):
        return np.linalg.norm(intrinsics.project(apply(np.linalg.inv(estimate), base_points)) - pixels, axis=-1)

    mask = np.ones(len(samples), dtype=bool)
    estimate = solve(mask)
    per_corner = errors(estimate, points, uv)
    loo = []
    for index in range(len(samples)):
        mask[index] = False
        loo.append(errors(solve(mask), points[index], uv[index]))
        mask[index] = True
    delta = np.linalg.inv(truth) @ estimate
    return dict(T_base_cam=estimate.tolist(), translation_mm=float(np.linalg.norm(delta[:3, 3]) * 1000),
                rotation_deg=float(np.rad2deg(Rotation.from_matrix(delta[:3, :3]).magnitude())),
                reprojection_rmse_px=float(np.sqrt(np.mean(per_corner**2))),
                loo_rmse_px=float(np.sqrt(np.mean(np.array(loo)**2))),
                per_pose_rmse_px=np.sqrt(np.mean(per_corner**2, axis=1)).tolist(),
                loo_per_pose_rmse_px=np.sqrt(np.mean(np.array(loo)**2, axis=1)).tolist())
