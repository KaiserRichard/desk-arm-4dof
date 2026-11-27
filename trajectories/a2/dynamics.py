"""Pure rigid-body dynamics derived from arm4.model [FROM FILE].

All dimensions, gravity, inertias and rotor armature originate in that model.
Zero/one/two factors and array dimensions are mathematical constants [COMPUTED].
No MuJoCo data or hidden mutable controller state is used.
"""
from dataclasses import dataclass

import numpy as np

from arm4.model import ARMATURE, GRAVITY, LENGTHS, mass_report


@dataclass(frozen=True)
class Dynamics:
    masses: tuple
    coefficients: tuple
    inertias: tuple
    yaw_inertia: float
    armature: tuple

    @classmethod
    def from_model(cls, payload_kg):
        """Combine the point payload at the tool with the gripper."""
        if not np.isfinite(payload_kg) or payload_kg < 0:
            raise ValueError("invalid payload")
        bodies = mass_report()["bodies"]
        names = ("upper_arm", "forearm", "gripper")
        masses = np.array([bodies[n]["mass_kg"] for n in names])
        centers = np.array([bodies[n]["com_m"][0] for n in names])
        inertias = np.array([np.diag(bodies[n]["inertia_kg_m2"]) for n in names])
        old_mass, old_center = masses[-1], centers[-1]
        masses[-1] += payload_kg
        centers[-1] = (old_mass * old_center + payload_kg * LENGTHS[-1]) / masses[-1]
        offset_inertia = (old_mass * (old_center - centers[-1])**2
                          + payload_kg * (LENGTHS[-1] - centers[-1])**2)
        inertias[-1, 1:] += offset_inertia
        coefficients = ((centers[0], 0., 0.),
                        (LENGTHS[0], centers[1], 0.),
                        (LENGTHS[0], LENGTHS[1], centers[2]))
        return cls(tuple(masses), coefficients, tuple(map(tuple, inertias)),
                   bodies["yaw_turret"]["inertia_kg_m2"][2][2],
                   (ARMATURE,) * 4)

    def terms(self, q, qd):
        """Return M and C(q,qd)qd+g using planar COM Jacobians and energy.

        Yaw/pitch mass coupling vanishes for the on-axis, diagonal inertias
        of the inherited model. The yaw inertia gradient supplies centrifugal
        and Coriolis coupling. Payload parallel-axis terms are counted once.
        """
        q, qd = np.asarray(q), np.asarray(qd)
        prefix = np.tril(np.ones((3, 3)))
        theta, omega = np.cumsum(q[1:]), np.cumsum(qd[1:])
        coefficients, mass = np.asarray(self.coefficients), np.asarray(self.masses)
        inertia = np.asarray(self.inertias)
        x, z = coefficients * np.cos(theta), coefficients * np.sin(theta)
        radial = x.sum(axis=1)
        dr, dh = -z @ prefix, x @ prefix
        yaw_rot = inertia[:, 0] * np.sin(theta)**2 + inertia[:, 2] * np.cos(theta)**2
        matrix = np.diag(self.armature).copy()
        matrix[0, 0] += np.dot(mass, radial**2) + yaw_rot.sum() + self.yaw_inertia
        matrix[1:, 1:] += (dr.T @ (mass[:, None] * dr)
                          + dh.T @ (mass[:, None] * dh)
                          + prefix.T @ (inertia[:, 1, None] * prefix))
        gradient = (2 * (mass * radial) @ dr
                    + ((inertia[:, 0] - inertia[:, 2]) * np.sin(2 * theta)) @ prefix)
        bias = np.empty(4)
        bias[0] = (gradient @ qd[1:]) * qd[0]
        bias[1:] = (dr.T @ (mass * (-x @ omega**2))
                    + dh.T @ (mass * (GRAVITY - z @ omega**2))
                    - gradient * qd[0]**2 / 2)
        return matrix, bias

    def inverse(self, q, qd, qdd):
        matrix, bias = self.terms(q, qd)
        return matrix @ np.asarray(qdd) + bias
