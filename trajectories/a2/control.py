"""Firmware-style, pure control and safety functions.

FSM sequencing/latching policy [ASSUMED]: WBR source is not supplied.
Safety position/rate thresholds [FROM FILE] via actuator_limits.
Gain choices [ASSUMED]; torque arithmetic and zero constants [COMPUTED].
"""
from dataclasses import dataclass
from enum import Enum

import numpy as np

from .dynamics import Dynamics
from .limits import Limits, actuator_limits


class Mode(str, Enum):
    IDLE = "IDLE"
    ARMED = "ARMED"
    RUN = "RUN"
    FAULT = "FAULT"


@dataclass(frozen=True)
class State:
    q: tuple
    qd: tuple
    mode: Mode = Mode.IDLE


@dataclass(frozen=True)
class Reference:
    q: tuple
    qd: tuple
    qdd: tuple


@dataclass(frozen=True)
class Params:
    dynamics: Dynamics
    limits: Limits
    controller: str
    kp: tuple
    kd: tuple


def parameters(controller="ct", payload_kg=.5):  # payload [ASSUMED, requested]
    if controller == "ct":
        # Common acceleration feedback bandwidth [ASSUMED]: wn=50 rad/s, zeta=1.
        kp, kd = (2500.,) * 4, (100.,) * 4
    elif controller == "pd":
        # Independent joint torque gains [ASSUMED], frozen across every plant.
        kp, kd = (100., 180., 90., 25.), (8., 12., 5., 1.2)
    else:
        raise ValueError("controller must be ct or pd")
    return Params(Dynamics.from_model(payload_kg), actuator_limits(), controller, kp, kd)


def violation(state, limits):
    q, qd = np.asarray(state.q), np.asarray(state.qd)
    if q.shape != (4,) or qd.shape != (4,) or not np.isfinite([q, qd]).all():
        return "invalid_state"
    box = np.asarray(limits.position)
    if np.any(q < box[:, 0]) or np.any(q > box[:, 1]):
        return "joint_limit"
    if np.any(np.abs(qd) > limits.velocity):
        return "velocity_limit"
    return ""


def reference_violation(ref, limits):
    if violation(State(ref.q, ref.qd), limits):
        return "invalid_reference"
    qdd = np.asarray(ref.qdd)
    if qdd.shape != (4,) or not np.isfinite(qdd).all():
        return "invalid_reference"
    if np.any(np.abs(qdd) > limits.acceleration):
        return "reference_acceleration"
    return ""


def safety_transition(mode, state, limits, event="tick"):
    """FAULT latches; reset only from valid stationary state, returns IDLE.

    Arming never generates torque; start needs a separate event. Disarm is
    accepted from ARMED/RUN. A violation faults even in IDLE/ARMED.
    """
    if mode == Mode.FAULT:
        # Reset speed threshold [ASSUMED] rad/s.
        return (Mode.IDLE if event == "reset" and not violation(state, limits)
                and np.max(np.abs(state.qd)) <= .01 else Mode.FAULT)
    if violation(state, limits) or event == "fault":
        return Mode.FAULT
    if event == "disarm":
        return Mode.IDLE
    if mode == Mode.IDLE and event == "arm":
        return Mode.ARMED
    if mode == Mode.ARMED and event == "start":
        return Mode.RUN
    return mode


def raw_torque(state, ref, params):
    """Unsaturated demand; pure, including all model calculations."""
    error = np.asarray(ref.q) - state.q
    rate_error = np.asarray(ref.qd) - state.qd
    feedback = np.asarray(params.kp) * error + np.asarray(params.kd) * rate_error
    if params.controller == "ct":
        return params.dynamics.inverse(state.q, state.qd, np.asarray(ref.qdd) + feedback)
    if params.controller == "pd":
        gravity = params.dynamics.inverse(state.q, np.zeros(4), np.zeros(4))
        return gravity + feedback
    raise ValueError("unknown controller")


def step(state, ref, params):
    """step(state, ref, params) -> torque; never mutates any input.

    The caller stores the FSM mode. The immediate guard suppresses torque on
    the violating sample even before the caller records the latched FAULT.
    Saturation is a torque clamp; it does not implicitly clear or arm the FSM.
    """
    if (state.mode != Mode.RUN or violation(state, params.limits)
            or reference_violation(ref, params.limits)):
        return np.zeros(4)
    return np.clip(raw_torque(state, ref, params),
                   -np.asarray(params.limits.torque), params.limits.torque)
