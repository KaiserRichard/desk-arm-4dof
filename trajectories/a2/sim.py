"""Sequential MuJoCo plant simulation with a held control command.

Control period [ASSUMED, requested] is imported from trajectory.DT.
Mismatch and friction test inputs [ASSUMED]. All output measurements [COMPUTED].
The point payload stays at the requested nominal mass during mismatch trials.
"""
from dataclasses import dataclass

import mujoco
import numpy as np

from arm4.model import load_model
from .control import (Mode, State, parameters, raw_torque, reference_violation,
                      safety_transition, step, violation)
from .trajectory import DT


@dataclass(frozen=True)
class Plant:
    mass_scale: float = 1.  # nominal multiplier [ASSUMED]
    friction: bool = False


# Joint order: yaw, shoulder, elbow, wrist. Joint output units [ASSUMED].
VISCOUS = np.array([.015, .025, .010, .004])  # N m s / rad
COULOMB = np.array([.040, .060, .025, .010])  # N m
FRICTION_WIDTH = .01  # tanh regularization, rad/s [ASSUMED]


def simulate(trajectory, controller="ct", plant=Plant(), payload_kg=.5):
    params = parameters(controller, payload_kg)
    model = load_model(payload_kg)
    payload_id = model.body("payload").id
    structure = [b for b in range(1, model.nbody) if b != payload_id]
    model.body_mass[structure] *= plant.mass_scale
    model.body_inertia[structure] *= plant.mass_scale
    model.dof_armature[:] *= plant.mass_scale
    if plant.friction:
        model.dof_damping[:] = VISCOUS
    data = mujoco.MjData(model)
    mujoco.mj_setConst(model, data)
    data.qpos[:] = trajectory.q[0]
    data.qvel[:] = trajectory.qd[0]
    site = model.site("tool").id
    mode = Mode.IDLE
    initial = State(tuple(data.qpos), tuple(data.qvel), mode)
    mode = safety_transition(mode, initial, params.limits, "arm")
    mode = safety_transition(mode, initial, params.limits, "start")
    records, fault_reason = [], ""
    for index, time in enumerate(trajectory.time):
        mujoco.mj_forward(model, data)
        state = State(tuple(data.qpos), tuple(data.qvel), mode)
        ref = trajectory.reference(index)
        reason = violation(state, params.limits) or reference_violation(ref, params.limits)
        mode = safety_transition(mode, state, params.limits, "fault" if reason else "tick")
        state = State(state.q, state.qd, mode)
        torque = step(state, ref, params)
        raw = raw_torque(state, ref, params) if mode == Mode.RUN else np.zeros(4)
        actual = data.site_xpos[site].copy()
        error = actual - trajectory.pose[index, :3]
        records.append(dict(time=float(time), segment=trajectory.labels[index],
                            q=data.qpos.copy(), qd=data.qvel.copy(),
                            actual=actual, target=trajectory.pose[index, :3].copy(),
                            error=error, error_norm=float(np.linalg.norm(error)),
                            torque=torque, raw=raw, mode=mode.value,
                            saturated=bool(np.any(np.abs(raw) > params.limits.torque))))
        if mode == Mode.FAULT:
            fault_reason = reason
            break
        if index < len(trajectory.time) - 1:
            data.ctrl[:] = torque
            if plant.friction:
                data.qfrc_applied[:] = -COULOMB * np.tanh(data.qvel / FRICTION_WIDTH)
            mujoco.mj_step(model, data)
    errors = np.array([r["error_norm"] for r in records])
    torques = np.array([r["torque"] for r in records])
    speeds = np.array([r["qd"] for r in records])
    position = np.array([r["q"] for r in records])
    box = np.asarray(params.limits.position)
    summary = dict(controller=controller, mass_scale=plant.mass_scale,
                   friction=plant.friction, payload_kg=payload_kg,
                   duration_s=records[-1]["time"], samples=len(records),
                   rms_error_mm=float(np.sqrt(np.mean(errors**2)) * 1000),
                   max_error_mm=float(errors.max() * 1000),
                   endpoint_error_mm=float(errors[-1] * 1000),
                   saturation_samples=sum(r["saturated"] for r in records),
                   max_torque_fraction=float(np.max(np.abs(torques) / params.limits.torque)),
                   max_velocity_fraction=float(np.max(np.abs(speeds) / params.limits.velocity)),
                   minimum_joint_margin_rad=float(np.min(np.minimum(
                       position - box[:, 0], box[:, 1] - position))),
                   peak_torque_Nm=np.max(np.abs(torques), axis=0).tolist(),
                   final_mode=mode.value, fault_reason=fault_reason,
                   warning_count=int(sum(w.number for w in data.warning)),
                   completed=len(records) == len(trajectory.time) and mode == Mode.RUN)
    return summary, records
