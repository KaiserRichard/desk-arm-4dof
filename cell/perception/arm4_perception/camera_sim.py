"""Optical coordinates: +X right, +Y down, +Z forward; depth is axial in metres."""
from dataclasses import dataclass
import os

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from .scene import TAG_COLORS, TAG_NAMES, transform


@dataclass(frozen=True)
class Intrinsics:
    width: int = 640
    height: int = 480
    fx: float = 600.
    fy: float = 600.
    cx: float = 320.
    cy: float = 240.
    near: float = .2
    far: float = 2.

    def project(self, xyz):
        return xyz[..., :2] / xyz[..., 2:3] * [self.fx, self.fy] + [self.cx, self.cy]

    def unproject(self, uv, depth):
        rays = (uv - [self.cx, self.cy]) / [self.fx, self.fy]
        return np.concatenate((rays, np.ones_like(rays[..., :1])), axis=-1) * np.asarray(depth)[..., None]


@dataclass(frozen=True)
class Noise:
    pixel_sigma: float = .5
    depth_noise: bool = True
    miss_probability: float = 0.
    occlusion_probability: float = 0.
    extrinsic_audit: bool = False


@dataclass(frozen=True)
class Frame:
    rgb: np.ndarray
    depth: np.ndarray
    corners: np.ndarray | None


def depth_sigma(depth):
    return .001 + .002 * depth**2


def color_corners(rgb):
    """Decode four independently colored, ordered corner patches from RGB only."""
    corners = []
    for color in TAG_COLORS:
        high = color != 0
        rows, cols = np.where(np.all(rgb[..., high] > 165, axis=-1)
                              & np.all(rgb[..., ~high] < 85, axis=-1))
        if not 3 <= len(rows) <= 80 or np.ptp(rows) > 9 or np.ptp(cols) > 9:
            return None
        corners.append([cols.mean() + .5, rows.mean() + .5])
    return np.asarray(corners)


def _intersect(local_camera, local_rays, size, cylinder):
    parallel = abs(local_rays) < 1e-12
    if not cylinder:
        direction = np.where(parallel, 1., local_rays)
        lower = (-size - local_camera) / direction
        upper = (size - local_camera) / direction
        enter = np.where(parallel, -np.inf, np.minimum(lower, upper)).max(axis=-1)
        exit_ = np.where(parallel, np.inf, np.maximum(lower, upper)).min(axis=-1)
        hit = ~np.any(parallel & (abs(local_camera) > size), axis=-1)
    else:
        planar_rays = local_rays[..., :2]
        quadratic = np.sum(planar_rays**2, axis=-1)
        half_linear = planar_rays @ local_camera[:2]
        constant = local_camera[:2] @ local_camera[:2] - size[0]**2
        discriminant = half_linear**2 - quadratic * constant
        root = np.sqrt(np.maximum(discriminant, 0))
        axis_parallel = quadratic < 1e-24
        denominator = np.where(axis_parallel, 1., quadratic)
        radial_low = np.where(axis_parallel, -np.inf, (-half_linear - root) / denominator)
        radial_high = np.where(axis_parallel, np.inf, (-half_linear + root) / denominator)
        axial_parallel = parallel[..., 2]
        axial_rays = np.where(axial_parallel, 1., local_rays[..., 2])
        cap_low = (-size[2] - local_camera[2]) / axial_rays
        cap_high = (size[2] - local_camera[2]) / axial_rays
        enter = np.maximum(radial_low, np.where(axial_parallel, -np.inf, np.minimum(cap_low, cap_high)))
        exit_ = np.minimum(radial_high, np.where(axial_parallel, np.inf, np.maximum(cap_low, cap_high)))
        hit = ((discriminant >= 0) & (~axis_parallel | (constant <= 0))
               & (~axial_parallel | (abs(local_camera[2]) <= size[2])))
    return np.where(hit & (exit_ >= np.maximum(enter, 0)), np.where(enter > 0, enter, exit_), np.inf)


class Camera:
    def __init__(self, scene, backend="auto"):
        if backend not in ("auto", "egl", "numpy"):
            raise ValueError("unknown camera backend")
        self.scene = scene
        self.intrinsics = Intrinsics()
        self.renderer = None
        self.backend = "numpy"
        self.fallback_reason = ""
        if backend == "egl" and os.environ.get("MUJOCO_GL") != "egl":
            raise ValueError("set MUJOCO_GL=egl before starting Python")
        if backend == "egl" or (backend == "auto" and os.environ.get("MUJOCO_GL") == "egl"):
            try:
                self.renderer = mujoco.Renderer(scene.model, self.intrinsics.height, self.intrinsics.width)
                self.renderer.update_scene(scene.data, camera="rgbd")
                self.renderer.render()
                self.backend = "egl"
            except (RuntimeError, ImportError, ValueError) as error:
                self.close()
                if backend == "egl":
                    raise RuntimeError("offscreen rendering unavailable") from error
                self.fallback_reason = type(error).__name__
        self._rays = None
        self._tags = {scene.model.geom(name).id: color for name, color in zip(TAG_NAMES, TAG_COLORS)}

    def close(self):
        if self.renderer is not None:
            self.renderer.close()
            self.renderer = None

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()

    def _raycast(self, pose):
        intr = self.intrinsics
        if self._rays is None:
            cols, rows = np.meshgrid(np.arange(intr.width) + .5, np.arange(intr.height) + .5)
            self._rays = intr.unproject(np.stack((cols, rows), axis=-1), 1.)
        model, data = self.scene.model, self.scene.data
        axes, camera = pose[:3, :3], pose[:3, 3]
        table = model.geom("table").id
        depth = -camera[2] / (self._rays @ axes[2])
        rgb = np.broadcast_to((model.geom_rgba[table, :3] * 255).astype(np.uint8), (*depth.shape, 3)).copy()
        signs = np.array(list(np.ndindex(2, 2, 2))) * 2 - 1
        for geom_id in range(model.ngeom):
            if geom_id == table:
                continue
            geom_axes = data.geom_xmat[geom_id].reshape(3, 3)
            center = data.geom_xpos[geom_id]
            cylinder = model.geom_type[geom_id] == mujoco.mjtGeom.mjGEOM_CYLINDER
            size = model.geom_size[geom_id][[0, 0, 1]] if cylinder else model.geom_size[geom_id]
            vertices = ((signs * size) @ geom_axes.T + center - camera) @ axes
            if np.any(vertices[:, 2] <= 0):
                raise ValueError("scene geom crosses the camera plane")
            uv = intr.project(vertices)
            left, top = np.maximum(np.floor(uv.min(axis=0)).astype(int), 0)
            right, bottom = np.minimum(np.ceil(uv.max(axis=0)).astype(int), [intr.width, intr.height])
            if left >= right or top >= bottom:
                continue
            region = np.s_[top:bottom, left:right]
            local_camera = (camera - center) @ geom_axes
            local_rays = self._rays[region] @ (axes.T @ geom_axes)
            hit_z = _intersect(local_camera, local_rays, size, cylinder)
            closer = hit_z < depth[region]
            depth[region][closer] = hit_z[closer]
            rgb[region][closer] = self._tags.get(geom_id, (model.geom_rgba[geom_id, :3] * 255).astype(np.uint8))
        return rgb, depth

    def render(self, audit_rng=None):
        if audit_rng is not None:
            offset = audit_rng.uniform(-.002, .002, 3)
            offset *= min(1., .002 / max(np.linalg.norm(offset), 1e-12))
            axis = audit_rng.normal(size=3)
            angle = np.deg2rad(audit_rng.uniform(-1., 1.))
            rotation = Rotation.from_rotvec(axis * angle / np.linalg.norm(axis)).as_matrix()
            return self._raycast(self.scene.camera_pose @ transform(offset, rotation))
        if self.renderer is None:
            return self._raycast(self.scene.camera_pose)
        self.renderer.update_scene(self.scene.data, camera="rgbd")
        rgb = self.renderer.render()
        self.renderer.enable_depth_rendering()
        try:
            return rgb, self.renderer.render().astype(float)
        finally:
            self.renderer.disable_depth_rendering()

    def capture(self, rng, noise=Noise(), fault=None, rendered=None):
        if fault not in (None, "miss", "partial", "spike", "depth_bias"):
            raise ValueError("unknown observation fault")
        if rendered is None or noise.extrinsic_audit:
            rendered = self.render(rng if noise.extrinsic_audit else None)
        rgb, depth = (array.copy() for array in rendered)
        if fault == "miss" or rng.random() < noise.miss_probability:
            rgb[:] = 0
        if fault == "partial" or rng.random() < noise.occlusion_probability:
            color = TAG_COLORS[rng.integers(len(TAG_COLORS))]
            high = color != 0
            rgb[np.all(rgb[..., high] > 165, axis=-1) & np.all(rgb[..., ~high] < 85, axis=-1)] = 40
        corners = color_corners(rgb)
        if corners is not None:
            corners += rng.normal(0., noise.pixel_sigma, corners.shape)
        depth[(depth < self.intrinsics.near) | (depth > self.intrinsics.far)] = np.nan
        if noise.depth_noise:
            depth += rng.normal(0., depth_sigma(depth))
        if corners is not None and fault in ("spike", "depth_bias"):
            col, row = corners.mean(axis=0).astype(int)
            radius = 0 if fault == "spike" else 9
            depth[row - radius:row + radius + 1, col - radius:col + radius + 1] += .020
        return Frame(rgb, depth, corners)
