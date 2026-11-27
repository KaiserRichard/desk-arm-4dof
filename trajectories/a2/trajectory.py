"""Quintic joint segments and exact Cartesian lines through analytic IK.

Geometry and joint boxes [FROM FILE]. New waypoints/durations, certification
spacing and planning reserves [ASSUMED]. Polynomial factors [COMPUTED].
Limit certification is dense sampling with reserve, not a continuous proof.
"""
from dataclasses import dataclass, replace

import numpy as np

from arm4.kin import fk, ik, jacobian
from arm4.model import LENGTHS
from .control import Reference

DT = .001  # control period in seconds [ASSUMED, requested]


def progress(u, duration):
    """Rest-to-rest quintic scalar and its exact time derivatives."""
    return (10*u**3 - 15*u**4 + 6*u**5,
            (30*u**2 - 60*u**3 + 30*u**4) / duration,
            (60*u - 180*u**2 + 120*u**3) / duration**2)


def jacobian_dot(q, qd):
    """Analytic time derivative of the inherited pose Jacobian."""
    yaw = q[0]
    angles, rates = np.cumsum(q[1:]), np.cumsum(qd[1:])
    horizontal = np.asarray(LENGTHS) * np.cos(angles)
    vertical = np.asarray(LENGTHS) * np.sin(angles)
    c, s = np.cos(yaw), np.sin(yaw)
    radial, radial_rate = horizontal.sum(), -(vertical * rates).sum()
    out = np.zeros((4, 4))
    out[:2, 0] = (-c*qd[0]*radial - s*radial_rate,
                  -s*qd[0]*radial + c*radial_rate)
    for j in range(3):
        dr = -vertical[j:].sum()
        dr_dot = -(horizontal[j:] * rates[j:]).sum()
        out[:3, j+1] = (-s*qd[0]*dr + c*dr_dot,
                        c*qd[0]*dr + s*dr_dot,
                        -(vertical[j:] * rates[j:]).sum())
    return out


@dataclass(frozen=True)
class Segment:
    name: str
    kind: str
    start: tuple
    end: tuple
    duration: float
    seed: tuple

    def sample(self, t):
        if not np.isfinite(t) or t < 0 or t > self.duration:
            raise ValueError("time outside segment")
        s, sd, sdd = progress(t / self.duration, self.duration)
        delta = np.asarray(self.end) - self.start
        target = np.asarray(self.start) + s * delta
        if self.kind == "joint":
            return Reference(tuple(target), tuple(sd * delta), tuple(sdd * delta))
        if self.kind != "line":
            raise ValueError("unknown segment kind")
        solutions = ik(target)
        q = solutions[np.argmin(np.linalg.norm(solutions - self.seed, axis=1))]
        j = jacobian(q)
        if np.linalg.cond(j) > 1e5:  # singularity rejection threshold [ASSUMED]
            raise ValueError("Cartesian path too near singularity")
        qs = np.linalg.solve(j, delta)
        qss = np.linalg.solve(j, -jacobian_dot(q, qs) @ qs)
        return Reference(tuple(q), tuple(qs * sd), tuple(qss * sd**2 + qs * sdd))


@dataclass(frozen=True)
class Trajectory:
    time: np.ndarray
    q: np.ndarray
    qd: np.ndarray
    qdd: np.ndarray
    pose: np.ndarray
    labels: tuple
    segments: tuple
    certification: dict

    def reference(self, index):
        return Reference(tuple(self.q[index]), tuple(self.qd[index]), tuple(self.qdd[index]))


def sampled_metrics(segment, dynamics, limits, spacing):
    # A minimum geometric resolution [ASSUMED] lets even very short legitimate
    # requests reach time scaling, without mistaking coarse samples for IK jumps.
    count = max(100, int(np.ceil(segment.duration / spacing)))
    refs = [segment.sample(t) for t in np.linspace(0, segment.duration, count + 1)]
    q, qd, qdd = [np.asarray([getattr(r, key) for r in refs]) for key in ("q", "qd", "qdd")]
    box = np.asarray(limits.position)
    if np.any(q < box[:, 0]) or np.any(q > box[:, 1]):
        raise ValueError("path exceeds joint position box")
    # Branch discontinuity check [ASSUMED]: adjacent q must obey speed ceiling
    # to within this dense-sampling interval. Real jumps cannot be time-scaled.
    if segment.kind == "line" and np.max(np.abs(np.diff(q, axis=0))) > .2:  # radians [ASSUMED]
        raise ValueError("IK branch discontinuity")
    torque = np.array([dynamics.inverse(*v) for v in zip(q, qd, qdd)])
    return dict(velocity=float(np.max(np.abs(qd) / limits.velocity)),
                acceleration=float(np.max(np.abs(qdd) / limits.acceleration)),
                torque=float(np.max(np.abs(torque) / limits.torque)))


def retime(segment, dynamics, limits):
    # Reserve ratio, iteration ceiling, stretch factor and screening resolution [ASSUMED].
    reserve, attempts, stretch, screen_spacing = .80, 32, 1.25, .01
    for _ in range(attempts):
        duration = np.ceil(segment.duration / DT) * DT
        segment = replace(segment, duration=duration)
        result = sampled_metrics(segment, dynamics, limits, screen_spacing)
        if max(result.values()) <= reserve:
            # Final certification includes control ticks and their midpoints.
            fine = sampled_metrics(segment, dynamics, limits, DT / 2)
            if max(fine.values()) <= reserve:
                return segment, fine
        segment = replace(segment, duration=segment.duration * stretch)
        if segment.duration > 60:  # seconds, infeasibility cap [ASSUMED]
            break
    raise ValueError("path cannot meet torque/speed/acceleration reserve")


def assemble(segments, dynamics, limits):
    timed, certificates = [], []
    for segment in segments:
        item, certificate = retime(segment, dynamics, limits)
        timed.append(item)
        certificates.append(certificate)
    rows, labels = [], []
    for index, segment in enumerate(timed):
        n = int(round(segment.duration / DT))
        # Keep exactly one copy of each rest-to-rest shared boundary.
        times = np.arange(n + 1) * DT
        times[-1] = segment.duration
        for t in times[(1 if index else 0):]:
            rows.append(segment.sample(float(t)))
            labels.append(segment.name)
    q, qd, qdd = [np.asarray([getattr(r, k) for r in rows]) for k in ("q", "qd", "qdd")]
    return Trajectory(np.arange(len(rows)) * DT, q, qd, qdd,
                      np.array([fk(v) for v in q]), tuple(labels), tuple(timed),
                      {k: max(c[k] for c in certificates) for k in certificates[0]})


def joint_segment(name, start, end, duration):
    return Segment(name, "joint", tuple(start), tuple(end), duration, tuple(start))


def line_segment(name, start_q, end_pose, duration):
    return Segment(name, "line", tuple(fk(start_q)), tuple(end_pose), duration, tuple(start_q))


def nearest(pose, seed):
    choices = ik(pose)
    return choices[np.argmin(np.linalg.norm(choices - seed, axis=1))]


def make_line(dynamics, limits):
    # Poses in metres/radians and starting duration in seconds [ASSUMED].
    seed = np.deg2rad([0., 65., -100., 35.])
    start = nearest([.30, -.10, .18, 0.], seed)
    return assemble([line_segment("cartesian_line", start, [.23, .13, .25, 0.], 1.2)],
                    dynamics, limits)


def make_cycle(dynamics, limits):
    # Joint degrees, poses (m,rad), segment/dwell durations (s) [ASSUMED].
    home = np.deg2rad([-30., 65., -100., 35.])
    above = nearest([.27, -.09, .22, 0.], home)
    down = nearest([.27, -.09, .13, 0.], above)
    lift = nearest([.27, -.09, .26, 0.], down)
    place = nearest([.23, .16, .16, 0.], lift)
    segments = [
        joint_segment("home_to_above", home, above, .8),
        line_segment("above_to_down", above, fk(down), .7),
        joint_segment("pickup_dwell", down, down, .15),
        line_segment("down_to_lift", down, fk(lift), .8),
        joint_segment("lift_to_place", lift, place, 1.),
        joint_segment("place_dwell", place, place, .15),
        joint_segment("place_to_home", place, home, 1.),
        joint_segment("home_dwell", home, home, .25),
    ]
    return assemble(segments, dynamics, limits)
