"""Homography-initialized planar PnP with axial-depth fusion, no scene access."""
from dataclasses import dataclass

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from .camera_sim import depth_sigma
from .scene import HALF_CUBE, MARKER, apply, transform


class NoDetection(ValueError):
    """A frame cannot be safely interpreted as a tabletop cube."""


@dataclass(frozen=True)
class Detection:
    T_cam_obj: np.ndarray
    reprojection_rmse_px: float
    top_depth_m: float
    depth_samples: int


def homography(source, target):
    rows = []
    for (sx, sy), (tx, ty) in zip(source, target):
        rows.extend(([-sx, -sy, -1, 0, 0, 0, tx*sx, tx*sy, tx],
                     [0, 0, 0, -sx, -sy, -1, ty*sx, ty*sy, ty]))
    _, singular, right = np.linalg.svd(rows)
    if singular[-1] < 1e-9:
        raise NoDetection("degenerate marker homography")
    return right[-1].reshape(3, 3)


def _initial_pose(intrinsics, uv):
    normalized = intrinsics.unproject(uv, 1.)[:, :2]
    matrix = homography(MARKER[:, :2], normalized)
    scale = np.copysign(2 / (np.linalg.norm(matrix[:, 0]) + np.linalg.norm(matrix[:, 1])), matrix[2, 2])
    first, second, center = (matrix * scale).T
    guess = np.column_stack((first, second, np.cross(first, second)))
    left, _, right = np.linalg.svd(guess)
    return transform(center, left @ right)


def _samples(frame, intrinsics):
    uv = frame.corners
    if uv is None or uv.shape != (4, 2) or not np.isfinite(uv).all():
        raise NoDetection("missing or invalid corner")
    if frame.depth.shape != (intrinsics.height, intrinsics.width):
        raise NoDetection("invalid depth dimensions")
    if np.any(uv < 2) or np.any(uv > [intrinsics.width - 2, intrinsics.height - 2]):
        raise NoDetection("clipped marker")
    edges = np.roll(uv, -1, axis=0) - uv
    lengths = np.linalg.norm(edges, axis=1)
    cross = edges[:, 0] * np.roll(edges[:, 1], -1) - edges[:, 1] * np.roll(edges[:, 0], -1)
    if np.any(lengths < 9) or np.any(lengths > 32) or np.any(cross > -35):
        raise NoDetection("inconsistent corner quadrilateral")
    center = uv.mean(axis=0)
    polygon = center + .65 * (uv - center)
    left, top = np.floor(polygon.min(axis=0)).astype(int)
    right, bottom = np.ceil(polygon.max(axis=0)).astype(int)
    cols, rows = np.meshgrid(np.arange(left, right), np.arange(top, bottom))
    pixels = np.stack((cols + .5, rows + .5), axis=-1)
    shifts = pixels[..., None, :] - polygon
    inside = np.all(edges[:, 0] * shifts[..., 1] - edges[:, 1] * shifts[..., 0] <= 0, axis=-1)
    axial = frame.depth[rows[inside], cols[inside]]
    if len(axial) < 35 or not np.isfinite(axial).all() or np.any((axial < intrinsics.near) | (axial > intrinsics.far)):
        raise NoDetection("missing or invalid top-face depth")
    axial_median = np.median(axial)
    if np.max(abs(axial - axial_median)) > .012:
        raise NoDetection("inconsistent top-face depth")
    size_px = np.mean(lengths)
    angles = np.arange(32) * (2 * np.pi / 32)
    ring = np.rint(center + 1.5 * size_px * np.stack((np.cos(angles), np.sin(angles)), axis=1) - .5).astype(int)
    in_bounds = np.all((ring >= 0) & (ring < [intrinsics.width, intrinsics.height]), axis=1)
    ring_z = frame.depth[ring[in_bounds, 1], ring[in_bounds, 0]]
    ring_z = ring_z[np.isfinite(ring_z)]
    if len(ring_z) < 12 or abs(np.median(ring_z) - axial_median - 2 * HALF_CUBE) > .008:
        raise NoDetection("top depth disagrees with surrounding table")
    return uv, pixels[inside], axial


def detect(frames, intrinsics):
    frames = tuple(frames)
    if not frames:
        raise NoDetection("no observations")
    corners, pixels, depth = zip(*(_samples(frame, intrinsics) for frame in frames))
    uv = np.mean(corners, axis=0)
    rays = intrinsics.unproject(np.concatenate(pixels), 1.)
    depth = np.concatenate(depth)
    initial = _initial_pose(intrinsics, uv)
    initial[:3, 3] = intrinsics.unproject(uv.mean(axis=0), np.median(depth))
    weights = depth_sigma(depth)

    def residual(parameters):
        rotation = Rotation.from_rotvec(parameters[3:]).as_matrix()
        center = parameters[:3]
        predicted = intrinsics.project(MARKER @ rotation.T + center)
        normal = rotation[:, 2]
        with np.errstate(divide="ignore", invalid="ignore"):
            denominator = rays @ normal
            denominator = np.where(abs(denominator) > 1e-6, denominator, np.copysign(1e-6, denominator))
            plane_depth = (normal @ center) / denominator
        return np.r_[((predicted - uv) * (np.sqrt(len(frames)) / .5)).ravel(), (plane_depth - depth) / weights]

    starts = (initial[:3, :3], Rotation.from_euler("z", np.arctan2((uv[1] - uv[0])[1],
                                                                 (uv[1] - uv[0])[0])).as_matrix()
              @ np.diag([1, -1, -1]))
    solutions = [least_squares(residual, np.r_[initial[:3, 3], Rotation.from_matrix(axes).as_rotvec()],
                               method="lm", x_scale="jac", max_nfev=100) for axes in starts]
    candidates = [item for item in solutions if item.success and np.isfinite(item.x).all()]
    if not candidates:
        raise NoDetection("pose refinement did not converge")
    solution = min(candidates, key=lambda item: item.cost)
    rotation = Rotation.from_rotvec(solution.x[3:]).as_matrix()
    center = solution.x[:3]
    top = transform(center, rotation)
    error = intrinsics.project(apply(top, MARKER)) - uv
    rmse = float(np.sqrt(np.mean(np.sum(error**2, axis=-1))))
    if (rmse > 1.2 or rotation[2, 2] > -.90 or abs(center[2] - np.median(depth)) > .004):
        raise NoDetection("fused pose is inconsistent with the tabletop tag")
    return Detection(transform(center - HALF_CUBE * rotation[:, 2], rotation), rmse, float(center[2]), len(depth))
