"""Analytic yaw + three-pitch kinematics in SI units.

q = [yaw, shoulder, elbow, wrist] (rad). Positive pitch lifts +X toward
+Z; pose = [x, y, z, phi], where phi = shoulder + elbow + wrist is an
*unwrapped* pitch scalar. This pose omits roll and has an ambiguous yaw
when x=y=0. ``ik`` chooses yaw=0 on that axis and returns all finite elbow,
signed-radius and joint-winding branches inside the joint limits.
"""

from __future__ import annotations

import math

import numpy as np

from .model import LENGTHS, LIMITS, SHOULDER_HEIGHT


def _vector(value, name):
    value = np.asarray(value, dtype=float)
    if value.shape != (4,) or not np.all(np.isfinite(value)):
        raise ValueError(f"{name} must be a finite length-4 vector")
    return value


def fk(q):
    """Return [x, y, z, unwrapped tool pitch] for a length-4 joint vector."""
    q = _vector(q, "q")
    angles = np.cumsum(q[1:])
    radial = np.dot(LENGTHS, np.cos(angles))
    height = SHOULDER_HEIGHT + np.dot(LENGTHS, np.sin(angles))
    return np.array([radial * np.cos(q[0]), radial * np.sin(q[0]),
                     height, angles[-1]])


def jacobian(q):
    """Return d[x,y,z,phi]/d[yaw,shoulder,elbow,wrist] (4 by 4)."""
    q = _vector(q, "q")
    angles = np.cumsum(q[1:])
    lengths = np.asarray(LENGTHS)
    horizontal = lengths * np.cos(angles)
    vertical = lengths * np.sin(angles)
    c, s = np.cos(q[0]), np.sin(q[0])
    result = np.zeros((4, 4))
    radial = horizontal.sum()
    result[0, 0], result[1, 0] = -s * radial, c * radial
    for j in range(3):
        dr = -vertical[j:].sum()
        result[:3, j + 1] = c * dr, s * dr, horizontal[j:].sum()
    result[3, 1:] = 1.0
    return result


def _windings(angle, lower, upper, tolerance=1e-10):
    """All equivalent angles in a closed finite interval."""
    period = 2 * math.pi
    first = math.ceil((lower - angle - tolerance) / period)
    last = math.floor((upper - angle + tolerance) / period)
    return [angle + period * k for k in range(first, last + 1)]


def ik(pose, check_limits=True):
    """Return an (n,4) array of analytic solutions; raise if none exist.

    Both signs of the horizontal radius and both elbow branches are tried.
    Pitch is preserved without wrapping, including at +/-pi. At an exact
    yaw-axis target yaw=0 is a representative of a continuum of solutions.
    With ``check_limits=False`` each geometric branch uses principal shoulder
    and elbow angles; wrist absorbs the requested pitch winding.
    """
    x, y, z, phi = _vector(pose, "pose")
    l1, l2, tool = LENGTHS
    radial = math.hypot(x, y)
    if radial == 0.0:
        yaw_radius = [(0.0, 0.0)]
    else:
        yaw = math.atan2(y, x)
        opposite = math.atan2(-y, -x)
        yaw_radius = [(yaw, radial), (opposite, -radial)]
    limits = np.asarray(LIMITS, dtype=float)
    solutions = []
    for yaw, signed_radius in yaw_radius:
        wx = signed_radius - tool * math.cos(phi)
        wz = z - SHOULDER_HEIGHT - tool * math.sin(phi)
        cosine = (wx * wx + wz * wz - l1 * l1 - l2 * l2) / (2 * l1 * l2)
        if cosine < -1 - 2e-12 or cosine > 1 + 2e-12:
            continue
        elbow_magnitude = math.acos(float(np.clip(cosine, -1, 1)))
        yaw_values = (_windings(yaw, *limits[0]) if check_limits else [yaw])
        for elbow in (elbow_magnitude, -elbow_magnitude):
            shoulder = math.atan2(wz, wx) - math.atan2(
                l2 * math.sin(elbow), l1 + l2 * math.cos(elbow))
            shoulder = math.atan2(math.sin(shoulder), math.cos(shoulder))
            elbows = (_windings(elbow, *limits[2]) if check_limits else [elbow])
            shoulders = (_windings(shoulder, *limits[1])
                         if check_limits else [shoulder])
            for yaw_q in yaw_values:
                for shoulder_q in shoulders:
                    for elbow_q in elbows:
                        wrist_q = phi - shoulder_q - elbow_q
                        q = np.array([yaw_q, shoulder_q, elbow_q, wrist_q])
                        if check_limits and (np.any(q < limits[:, 0] - 1e-10)
                                             or np.any(q > limits[:, 1] + 1e-10)):
                            continue
                        if not any(np.max(np.abs(q - old)) < 1e-10
                                   for old in solutions):
                            solutions.append(q)
    if not solutions:
        raise ValueError("pose is unreachable within the requested joint limits")
    return np.asarray(solutions)
