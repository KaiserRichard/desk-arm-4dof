"""Offline reference certification and immutable native dispatch state."""

from dataclasses import dataclass, replace
from math import isfinite
from numbers import Real
import struct

import mujoco
import numpy as np

from vendor.a5b.rig import host_link as wire
from vendor.a5b.rig.arm4 import kin
from vendor.a5b.rig.arm4.model import JOINT_NAMES, LIMITS
from vendor.a7.arm4_perception.scene import Scene


MS_NS = 1_000_000
MS_US = 1_000
SECOND_NS = 1_000_000_000
UINT32_MAX = 2**32 - 1
MAX_ROS_NS = 2**31 * SECOND_NS - 1
MAX_LEG_MS = 60_000
GAP_MS = 3
MIN_TABLE_M = .005
SAMPLE_NS = 500_000
CHORD_RAD = .005
MAX_POSITION_DELTA = .005
MAX_TCP_DELTA = .005
MAX_VELOCITY_DELTA = .10
MAX_ACCEL_DELTA = 2.
MAX_SHIFT_NS = 10 * MS_NS
MAX_HOST_GAP = 5
MAX_OBSERVATION_AGE = 2
MAX_CLOCK_SKEW_NS = 500_000
MAX_STATUS_AGE = 5
ACK_WINDOW = 20
MAX_LEAD_MS = 100
REST_RAD_S = .05
REFERENCE_MATCH_RAD = 2e-6
ZERO = (0.,) * len(JOINT_NAMES)
RUN, FAULT = 3, 4


def integer(value, low, high):
    return type(value) is int and low <= value <= high


def finite(value):
    return isinstance(value, Real) and not isinstance(value, (bool, np.bool_)) and isfinite(value)


def ros_ns(sec, nanosec):
    if not integer(sec, -(2**31), 2**31 - 1) or not integer(nanosec, 0, SECOND_NS - 1):
        raise ValueError("invalid ROS sec/nanosec representation")
    return sec * SECOND_NS + nanosec


def vector(values):
    return isinstance(values, tuple) and len(values) == len(JOINT_NAMES) and all(map(finite, values))


@dataclass(frozen=True)
class Knot:
    ns: int
    q: tuple
    v: tuple = ()
    a: tuple = ()
    effort: tuple = ()


@dataclass(frozen=True)
class Trajectory:
    names: tuple
    knots: tuple
    stamp_ns: int = 0
    unit: str = "rad"
    multi_dof: bool = False


@dataclass(frozen=True)
class ActionLimits:
    path_q: tuple = (.020,) * len(JOINT_NAMES)
    path_v: tuple = (.25,) * len(JOINT_NAMES)
    goal_q: tuple = (.005,) * len(JOINT_NAMES)
    goal_v: tuple = (.05,) * len(JOINT_NAMES)
    slack_ns: int = 200 * MS_NS


def action_limits(path=(), goal=(), slack_ns=0, *, component=False):
    """Rows are (joint name, position, velocity, acceleration), in SI units."""
    defaults = ActionLimits()
    if component or not integer(slack_ns, 0, MAX_LEG_MS * MS_NS):
        raise ValueError("unsupported component tolerance or invalid goal-time tolerance")

    def resolve(rows, position, velocity):
        result = dict(zip(JOINT_NAMES, zip(position, velocity), strict=True))
        seen = set()
        for row in rows:
            if not isinstance(row, tuple) or len(row) != 4:
                raise ValueError("invalid tolerance row")
            name, pos, vel, acc = row
            if not isinstance(name, str) or name not in result or name in seen:
                raise ValueError("invalid or duplicate tolerance joint")
            if not all(finite(value) and value >= 0 for value in (pos, vel, acc)) or acc:
                raise ValueError("unobservable acceleration or unsupported tolerance erasure")
            seen.add(name)
            result[name] = pos or result[name][0], vel or result[name][1]
        return tuple(zip(*result.values(), strict=True))

    return ActionLimits(*resolve(path, defaults.path_q, defaults.path_v),
                        *resolve(goal, defaults.goal_q, defaults.goal_v), slack_ns or defaults.slack_ns)


def coefficients(start, end, duration, mode):
    """Ascending power coefficients in local normalized time."""
    first, last = np.array(start.q), np.array(end.q)
    if mode == 1:
        return np.array([first, last - first])
    initial_v, final_v = np.array(start.v) * duration, np.array(end.v) * duration
    if mode == 3:
        delta = last - first
        return np.array([first, initial_v, 3 * delta - 2 * initial_v - final_v,
                         -2 * delta + initial_v + final_v])
    initial_a, final_a = np.array(start.a) * duration**2, np.array(end.a) * duration**2
    delta = last - first - initial_v - initial_a / 2
    rise = final_v - initial_v - initial_a
    bend = final_a - initial_a
    return np.array([first, initial_v, initial_a / 2,
                     10 * delta - 4 * rise + bend / 2,
                     -15 * delta + 7 * rise - bend,
                     6 * delta - 3 * rise + bend / 2])


@dataclass(frozen=True)
class Span:
    start_ns: int
    end_ns: int
    coeff: tuple

    def sample(self, stamps):
        poly = np.polynomial.polynomial
        duration = (self.end_ns - self.start_ns) / SECOND_NS
        local = (np.asarray(stamps) - self.start_ns) / (self.end_ns - self.start_ns)
        values = np.asarray(self.coeff)
        return np.stack([poly.polyval(local, poly.polyder(values, order)).T / duration**order
                         for order in range(3)], axis=-2)


def span(start, end, mode):
    duration = (end.ns - start.ns) / SECOND_NS
    values = coefficients(start, end, duration, mode)
    if not np.isfinite(values).all():
        raise ValueError("nonfinite reference polynomial")
    return Span(start.ns, end.ns, tuple(map(tuple, values)))


@dataclass(frozen=True)
class Reference:
    knots: tuple
    spans: tuple
    mode: int
    stamp_ns: int = 0

    @property
    def end_ns(self):
        return self.knots[-1].ns

    def sample(self, stamps):
        scalar = np.ndim(stamps) == 0
        stamps = np.atleast_1d(stamps)
        result = np.empty(stamps.shape + (3, len(JOINT_NAMES)))
        indices = np.searchsorted([part.end_ns for part in self.spans], stamps, side="right")
        indices = np.minimum(indices, len(self.spans) - 1)
        for idx, part in enumerate(self.spans):
            active = indices == idx
            result[active] = part.sample(stamps[active].clip(part.start_ns, part.end_ns))
        result[stamps < 0] = (self.knots[0].q, ZERO, ZERO)
        result[stamps > self.end_ns] = (self.knots[-1].q, ZERO, ZERO)
        for knot in self.knots:
            equal = stamps == knot.ns
            result[equal, 0] = knot.q
            if knot.v:
                result[equal, 1] = knot.v
            if knot.a:
                result[equal, 2] = knot.a
        return result[0] if scalar else result


def accept_reference(trajectory):
    names = trajectory.names
    if (not isinstance(names, tuple) or len(names) != len(JOINT_NAMES)
            or not all(isinstance(name, str) for name in names) or set(names) != set(JOINT_NAMES)):
        raise ValueError("invalid joint names")
    if trajectory.unit != "rad" or trajectory.multi_dof or not integer(trajectory.stamp_ns, 0, MAX_ROS_NS):
        raise ValueError("invalid units, multi-DOF or header stamp")
    if not isinstance(trajectory.knots, tuple) or not 2 <= len(trajectory.knots) <= 512:
        raise ValueError("invalid knot count")
    order = tuple(names.index(name) for name in JOINT_NAMES)
    canonical, previous, layout = [], -1, None
    for knot in trajectory.knots:
        if (not isinstance(knot, Knot) or not integer(knot.ns, 0, MAX_LEG_MS * MS_NS)
                or knot.ns <= previous or (not canonical and knot.ns != 0)):
            raise ValueError("invalid or non-increasing knot time; first knot must be zero")
        if (not vector(knot.q) or not all(isinstance(item, tuple) and (not item or vector(item))
                                        for item in (knot.v, knot.a))
                or not isinstance(knot.effort, tuple) or knot.effort or (knot.a and not knot.v)):
            raise ValueError("invalid positions, derivatives or effort")
        mode = 5 if knot.a else 3 if knot.v else 1
        if layout is not None and layout != mode:
            raise ValueError("mixed knot derivative layout")
        vectors = [tuple(float(values[idx]) for idx in order) if values else ()
                   for values in (knot.q, knot.v, knot.a)]
        canonical.append(Knot(knot.ns, *vectors))
        previous, layout = knot.ns, mode
    spans = tuple(span(start, end, layout) for start, end in zip(canonical, canonical[1:]))
    return Reference(tuple(canonical), spans, layout, trajectory.stamp_ns)


class Geometry:
    """Same staged arm/table model and nonadjacent geom pairs as preflight."""

    def __init__(self):
        self.scene = Scene()
        model = self.scene.model
        if tuple(model.joint(idx).name for idx in range(model.njnt)) != JOINT_NAMES:
            raise ValueError("collision scene joint order mismatch")
        groups = [[model.geom("base").id]] + [
            np.flatnonzero(model.geom_bodyid == model.body(name).id)
            for name in ("yaw_turret", "upper_arm", "forearm", "gripper")]
        self.pairs = [(first, second) for idx, group in enumerate(groups)
                      for farther in groups[idx + 2:] for first in group for second in farther]

    def sample(self, joints):
        scene = self.scene
        scene.data.qpos[:] = joints
        mujoco.mj_kinematics(scene.model, scene.data)
        return scene.clearance(), min(mujoco.mj_geomDistance(scene.model, scene.data, first, second, .1, None)
                                      for first, second in self.pairs)


@dataclass(frozen=True)
class NativeConfig:
    limits: tuple
    velocities: tuple
    accelerations: tuple
    fraction: float
    min_s: float


def wire_q(values):
    return tuple(map(float, np.asarray(values, dtype=np.float32)))


def native_duration(start, end, requested_ms, config):
    cast = np.float32
    displacement = abs(np.asarray(end, dtype=cast) - np.asarray(start, dtype=cast))
    velocity = cast(1.875) * displacement / (np.asarray(config.velocities, dtype=cast) * cast(config.fraction))
    acceleration = np.sqrt(cast(5.77350269) * displacement /
                           (np.asarray(config.accelerations, dtype=cast) * cast(config.fraction)))
    ticks = lambda seconds: int(np.ceil(seconds * cast(1000.) - cast(.001)))
    minimum_ms = ticks(max(cast(config.min_s), velocity.max(), acceleration.max()))
    requested_s = cast(requested_ms) / cast(1000.)
    applied_ms = max(minimum_ms, ticks(requested_s))
    return applied_ms, float(cast(applied_ms) / cast(1000.))


@dataclass(frozen=True)
class Segment:
    start_ms: int
    requested_ms: int
    applied_ms: int
    applied_s: float
    target: tuple


@dataclass(frozen=True)
class Plan:
    original: Reference
    shaped: Reference
    segments: tuple
    tolerances: ActionLimits


def native_shape(original, config):
    shaped = [Knot(0, wire_q(original.knots[0].q), ZERO, ZERO)]
    segments, arrivals = [], [0]
    for idx, (start, end) in enumerate(zip(original.knots, original.knots[1:])):
        if idx:
            shaped.append(replace(shaped[-1], ns=shaped[-1].ns + GAP_MS * MS_NS))
        requested_ms = (end.ns - start.ns + MS_NS - 1) // MS_NS
        target = wire_q(end.q)
        duration_ms, duration_s = native_duration(shaped[-1].q, target, requested_ms, config)
        segments.append(Segment(shaped[-1].ns // MS_NS, requested_ms, duration_ms, duration_s, target))
        arrivals.append(shaped[-1].ns + duration_ms * MS_NS)
        shaped.append(Knot(arrivals[-1], target, ZERO, ZERO))
    spans = tuple(span(start, end, 5) for start, end in zip(shaped, shaped[1:]))
    return Reference(tuple(shaped), spans, 5), tuple(segments), arrivals


def grid(reference):
    base = np.arange(0, reference.end_ns, SAMPLE_NS, dtype=np.int64)
    stamps = np.array([knot.ns for knot in reference.knots])
    return np.unique(np.concatenate((base, stamps, stamps[1:] - 1, stamps[:-1] + 1)))


def extrema(reference):
    """Joint/velocity extrema at endpoints and derivative roots of each span."""
    poly = np.polynomial.polynomial
    positions, velocities = [], []
    for part in reference.spans:
        duration = (part.end_ns - part.start_ns) / SECOND_NS
        for order, output in enumerate((positions, velocities)):
            values = poly.polyder(np.asarray(part.coeff), order)
            per_joint = []
            for column in values.T:
                roots = poly.polyroots(poly.polyder(column))
                locations = [0., 1., *(root.real for root in roots if abs(root.imag) < 1e-9 and 0 < root.real < 1)]
                samples = poly.polyval(locations, column) / duration**order
                per_joint.append((samples.min(), samples.max()))
            output.append(per_joint)
    return np.array(positions), np.array(velocities)


def safety(reference, positions, geometry, config, *, native):
    ranges = np.asarray(config.limits)
    low, high = np.maximum(ranges[:, 0], LIMITS[:, 0]), np.minimum(ranges[:, 1], LIMITS[:, 1])
    joint_bounds, speed_bounds = extrema(reference)
    reasons = []
    if not np.isfinite([joint_bounds, speed_bounds]).all() or not np.isfinite(positions).all():
        return {}, ["nonfinite"]
    if (np.any(joint_bounds[..., 0] < low) or np.any(joint_bounds[..., 1] > high)
            or np.any(positions < low) or np.any(positions > high)):
        reasons.append("joint_limit")
    speed = np.max(abs(speed_bounds), axis=(0, 2))
    if np.any(speed > config.velocities):
        reasons.append("velocity_limit")
    samples = [positions]
    if native:
        for start, end in zip(reference.knots, reference.knots[1:]):
            displacement = np.array(end.q) - start.q
            count = int(np.ceil(np.max(abs(displacement)) / CHORD_RAD))
            if count:
                samples.append(start.q + np.linspace(0., 1., count + 1)[:, None] * displacement)
    points = np.unique(np.concatenate(samples), axis=0)
    margins = np.array([geometry.sample(point) for point in points])
    table, separation = np.min(margins, axis=0)
    contacts = int(np.count_nonzero(margins[:, 1] <= 0))
    if not np.isfinite(margins).all():
        reasons.append("nonfinite_geometry")
    if table < MIN_TABLE_M:
        reasons.append("table_clearance")
    if contacts:
        reasons.append("self_collision")
    return dict(table_min_mm=float(table * 1000), self_min_mm=float(separation * 1000),
                self_hits=contacts, samples=len(points), peak_rad_s=float(speed.max())), reasons


def tcp(points):
    qbase, qshoulder, qelbow, qwrist = points.T
    pitch = qshoulder + qelbow
    wrist = pitch + qwrist
    upper, forearm, tool = kin.LENGTHS
    radius = upper * np.cos(qshoulder) + forearm * np.cos(pitch) + tool * np.cos(wrist)
    height = kin.SHOULDER_HEIGHT + upper * np.sin(qshoulder) + forearm * np.sin(pitch) + tool * np.sin(wrist)
    return np.column_stack((radius * np.cos(qbase), radius * np.sin(qbase), height))


@dataclass(frozen=True)
class Assessment:
    plan: Plan | None
    reasons: tuple
    metrics: dict


def assess(original, geometry, config, *, allow_reshape=False, tolerances=ActionLimits()):
    if any(abs(value) > 4 * np.pi for knot in original.knots for value in knot.q):
        return Assessment(None, ("original_joint_limit",), {})
    if (not isinstance(tolerances, ActionLimits)
            or any(not vector(bounds) or min(bounds) <= 0 for bounds in
                   (tolerances.path_q, tolerances.path_v, tolerances.goal_q, tolerances.goal_v))
            or not integer(tolerances.slack_ns, 0, MAX_LEG_MS * MS_NS)):
        return Assessment(None, ("invalid_action_limits",), {})
    shaped, segments, arrivals = native_shape(original, config)
    if shaped.end_ns > MAX_LEG_MS * MS_NS:
        return Assessment(None, ("native_duration_bounds",), {})
    elapsed = np.union1d(grid(original), grid(shaped))
    first, second = original.sample(elapsed), shaped.sample(elapsed)
    phase = np.union1d(grid(original) / original.end_ns, grid(shaped) / shaped.end_ns)
    first_phase = original.sample(np.rint(phase * original.end_ns).astype(np.int64))[:, 0]
    second_phase = shaped.sample(np.rint(phase * shaped.end_ns).astype(np.int64))[:, 0]
    delta = np.max(abs(first - second), axis=0)
    phase_delta = np.max(abs(first_phase - second_phase), axis=0)
    tool_delta = np.linalg.norm(tcp(first[:, 0]) - tcp(second[:, 0]), axis=1).max()
    tool_phase_delta = np.linalg.norm(tcp(first_phase) - tcp(second_phase), axis=1).max()
    original_times = [knot.ns for knot in original.knots]
    shift = max(abs(before - after) for before, after in zip(original_times, arrivals, strict=True))
    duration_delta = shaped.end_ns - original.end_ns
    metrics = dict(original_knot_ns=original_times, native_arrival_ns=arrivals,
                   native_start_ms=[item.start_ms for item in segments],
                   native_requested_ms=[item.requested_ms for item in segments],
                   native_applied_ms=[item.applied_ms for item in segments],
                   original_duration_ns=original.end_ns, shaped_duration_ns=shaped.end_ns,
                   duration_delta_ns=duration_delta, max_knot_shift_ns=shift, reference_degree=original.mode,
                   joint_delta_rad=float(max(delta[0])), joint_phase_delta_rad=float(max(phase_delta)),
                   velocity_delta_rad_s=float(max(delta[1])) if original.mode >= 3 else None,
                   acceleration_delta_rad_s2=float(max(delta[2])) if original.mode == 5 else None,
                   tcp_delta_m=float(tool_delta), tcp_phase_delta_m=float(tool_phase_delta))
    reasons = [] if allow_reshape is True else ["no_reshape_authority"]
    for name, reference, samples in (("original", original, first), ("native", shaped, second)):
        safe_metrics, unsafe = safety(reference, samples[:, 0], geometry, config, native=name == "native")
        metrics.update({f"{name}_{key}": value for key, value in safe_metrics.items()})
        reasons.extend(f"{name}_{reason}" for reason in unsafe)
    if not np.isfinite([first, second]).all():
        reasons.append("nonfinite_reference")
    if np.any(np.maximum(delta[0], phase_delta) > np.minimum(MAX_POSITION_DELTA, tolerances.path_q)):
        reasons.append("joint_path_delta")
    if max(tool_delta, tool_phase_delta) > MAX_TCP_DELTA:
        reasons.append("tcp_path_delta")
    if original.mode >= 3 and np.any(delta[1] > np.minimum(MAX_VELOCITY_DELTA, tolerances.path_v)):
        reasons.append("velocity_delta")
    if original.mode == 5 and max(delta[2]) > MAX_ACCEL_DELTA:
        reasons.append("acceleration_delta")
    if shift > MAX_SHIFT_NS or abs(duration_delta) > MAX_SHIFT_NS:
        reasons.append("knot_or_duration_delta")
    if duration_delta > tolerances.slack_ns:
        reasons.append("goal_time_budget")
    terminal = original.knots[-1]
    if (np.any(abs(np.array(terminal.q) - shaped.knots[-1].q) > tolerances.goal_q)
            or (terminal.v and np.any(abs(np.array(terminal.v)) > tolerances.goal_v))):
        reasons.append("terminal_tolerance")
    return Assessment(None if reasons else Plan(original, shaped, segments, tolerances), tuple(reasons), metrics)


@dataclass(frozen=True)
class Clock:
    host_ms: int
    ros_ns: int
    observed_ms: int


@dataclass(frozen=True)
class Ack:
    firmware_ms: int
    seq: int
    msg: int
    code: int
    duration: float


@dataclass(frozen=True)
class Status:
    firmware_ms: int
    state: int
    flags: int
    depth: int
    q: tuple
    qd: tuple
    ref: tuple

    @property
    def ready(self):
        required = wire.FLAG_HOMED | wire.FLAG_TRAJ_IDLE | wire.FLAG_TORQUE_EN
        prohibited = wire.FLAG_BRAKING | wire.FLAG_ESTOP | wire.FLAG_HOST_LOST
        return (self.state == RUN and self.depth == 0 and (self.flags & required) == required
                and not self.flags & prohibited)


@dataclass(frozen=True)
class Submission:
    epoch: int
    goal_id: int
    plan: Plan | None


@dataclass(frozen=True)
class State:
    phase: str = "idle"
    epoch: int = 0
    last_goal: int = 0
    seq: int = 0
    last_tx_ms: int = -1
    clock: Clock | None = None
    anchor_ns: int | None = None
    feedback: Status | None = None
    plan: Plan | None = None
    start_ms: int = 0
    index: int = 0
    command_seq: int | None = None
    dispatched_ms: int = -1
    native_start_ms: int = -1
    stop_required: bool = False


@dataclass(frozen=True)
class Decision:
    state: State
    event: str = ""
    frame: bytes = b""
    receipt_seq: int | None = None


def parse_feedback(message, stamp_us, payload):
    if (not integer(stamp_us, 0, UINT32_MAX * MS_US) or stamp_us % MS_US):
        raise ValueError("invalid firmware time representation")
    stamp = stamp_us // MS_US
    if message == wire.MSG_ACK:
        ack = wire.parse_ack(payload)
        return Ack(stamp, ack["seq"], ack["msg"], ack["code"], ack["duration"])
    if message == wire.MSG_STATUS:
        status = wire.parse_status(payload)
        if status["time_ms"] != stamp:
            raise ValueError("inconsistent firmware status time")
        return Status(stamp, status["state"], status["flags"], status["depth"], status["q"],
                      status["qd"], status["q_ref"])
    raise ValueError("unexpected firmware message type")


def clock_offset(clock):
    return clock.ros_ns - clock.observed_ms * MS_NS


def own_clock(clock):
    return integer(clock.host_ms, 0, UINT32_MAX) and integer(clock.observed_ms, 0, clock.host_ms)


def clock_error(state, clock):
    if not own_clock(clock) or not integer(clock.ros_ns, 0, MAX_ROS_NS):
        return "invalid_clock_representation"
    if clock.host_ms - clock.observed_ms > MAX_OBSERVATION_AGE:
        return "stale_clock"
    if state.clock is not None:
        previous = state.clock
        if not 0 < clock.host_ms - previous.host_ms <= MAX_HOST_GAP:
            return "host_clock_gap_or_rewind"
        if clock.ros_ns <= previous.ros_ns or clock.observed_ms <= previous.observed_ms:
            return "paused_or_backward_ros_clock"
        offset = clock_offset(clock)
        if (abs(offset - clock_offset(previous)) > MAX_CLOCK_SKEW_NS
                or abs(offset - state.anchor_ns) > MAX_CLOCK_SKEW_NS):
            return "ros_clock_jump_or_drift"
    return ""


def emit(state, host_ms, message, payload, event):
    if not integer(host_ms, 0, UINT32_MAX) or host_ms <= state.last_tx_ms or state.seq >= UINT32_MAX:
        return Decision(state, "wire_clock_or_sequence_exhausted")
    sequence = state.seq + 1
    frame = wire.encode_frame(message, sequence, payload, host_ms * MS_US)
    return Decision(replace(state, seq=sequence, last_tx_ms=host_ms), event, frame, sequence)


def latch(state, host_ms, reason):
    inflight = state.phase in ("ack", "running") or state.stop_required
    held = replace(state, phase="hold", plan=None, command_seq=None, stop_required=inflight)
    if inflight and state.phase != "hold":
        stop = emit(held, host_ms, wire.CMD_STOP, b"", reason)
        if stop.frame:
            return stop
    return Decision(held, reason)


def close(actual, wanted, tolerance):
    return all(abs(actual_value - target) <= limit for actual_value, target, limit in
               zip(actual, wanted, tolerance, strict=True))


def fresh_status(status, host_ms):
    return (integer(host_ms, 0, UINT32_MAX) and isinstance(status, Status)
            and integer(status.firmware_ms, 0, host_ms - 1)
            and host_ms - status.firmware_ms <= MAX_STATUS_AGE
            and integer(status.state, 0, FAULT) and integer(status.depth, 0, 255) and integer(status.flags, 0, 255)
            and all(map(vector, (status.q, status.qd, status.ref))))


def check_path(plan, feedback, start_ms):
    elapsed = (feedback.firmware_ms - start_ms) * MS_NS
    if elapsed < 0:
        return True
    desired, speed, _ = plan.original.sample(elapsed)
    return (close(feedback.q, desired, plan.tolerances.path_q)
            and close(feedback.qd, speed, plan.tolerances.path_v))


def step(state, clock, *, submission=None, status=None, acks=(), cancel=False,
         reset=False, recovery_confirmed=False, poll=False):
    """Pure host decision; only the caller can exchange bytes or attest recovery."""
    now = clock.host_ms
    newest = state.feedback
    if status is not None and fresh_status(status, now) and (newest is None or status.firmware_ms > newest.firmware_ms):
        newest = status
    state = replace(state, feedback=newest)
    fresh = newest if fresh_status(newest, now) else None
    if state.phase == "hold":
        if (reset and submission is None and not cancel and recovery_confirmed and fresh is not None
                and fresh is status and fresh.firmware_ms > state.last_tx_ms and fresh.ready
                and type(now) is int and now > state.last_tx_ms
                and close(fresh.qd, ZERO, (REST_RAD_S,) * len(ZERO)) and own_clock(clock)
                and integer(clock.ros_ns, 0, MAX_ROS_NS) and now - clock.observed_ms <= MAX_OBSERVATION_AGE):
            return Decision(State(epoch=state.epoch + 1, seq=state.seq, last_tx_ms=state.last_tx_ms,
                                  clock=clock, anchor_ns=clock_offset(clock), feedback=fresh), "explicit_reset")
        return Decision(state, "hold_reject_goal" if submission is not None else "hold_latched")

    error = clock_error(state, clock)
    if error:
        return latch(state, now, error)
    state = replace(state, clock=clock, anchor_ns=clock_offset(clock) if state.anchor_ns is None else state.anchor_ns)
    if fresh is not None and fresh.state == FAULT:
        return latch(state, now, "native_fault")
    if cancel:
        return latch(state, now, "cancel_interlock") if state.phase != "idle" else Decision(state, "no_active_goal")
    event, receipt_seq = "", None
    if submission is not None:
        if (not integer(submission.epoch, state.epoch, state.epoch)
                or not integer(submission.goal_id, state.last_goal + 1, UINT32_MAX)):
            event, submission = "stale_goal_epoch_or_id", None
        else:
            state = replace(state, last_goal=submission.goal_id)
            if not isinstance(submission.plan, Plan):
                event, submission = "invalid_or_uncertified_goal", None
            elif state.phase != "idle":
                return latch(state, now, "preempt_rejected_interlock")
    if state.phase == "idle" and event:
        return Decision(state, event)
    if state.phase != "idle" and (fresh is None or fresh.state != RUN or fresh.flags & wire.FLAG_BRAKING):
        return latch(state, now, "missing_or_unready_status")
    if status is not None and fresh is status and state.phase in ("ack", "running"):
        if not check_path(state.plan, fresh, state.start_ms):
            return latch(state, now, "path_tolerance_violated")

    if state.phase == "idle" and submission is not None:
        plan = submission.plan
        start = now
        if plan.original.stamp_ns:
            ros_now = clock.ros_ns + (now - clock.observed_ms) * MS_NS
            lead = plan.original.stamp_ns - ros_now
            if not 0 <= lead <= MAX_LEAD_MS * MS_NS or lead % MS_NS:
                return Decision(state, "stale_or_unrepresentable_header_stamp")
            start += lead // MS_NS
        if (start + (plan.original.end_ns + plan.tolerances.slack_ns + MS_NS - 1) // MS_NS >= UINT32_MAX
                or state.seq >= UINT32_MAX - 1):
            return Decision(state, "wire_clock_or_sequence_exhausted")
        state = replace(state, phase="waiting", plan=plan, start_ms=start, index=0)
        event = "goal_staged"

    if state.phase == "ack":
        if now > state.dispatched_ms + ACK_WINDOW:
            return latch(state, now, "ack_timeout")
        matches = [ack for ack in acks if ack.seq == state.command_seq and ack.msg == wire.CMD_MOVE_JOINT
                   and integer(ack.firmware_ms, state.dispatched_ms, now - 1)]
        if matches:
            segment = state.plan.segments[state.index]
            if any(ack.code != 0 for ack in matches):
                return latch(state, now, "native_nack")
            if any(not finite(ack.duration) or ack.duration != segment.applied_s for ack in matches):
                return latch(state, now, "unexpected_applied_duration")
            if any(ack.firmware_ms != state.dispatched_ms for ack in matches):
                return latch(state, now, "native_start_timing_mismatch")
            event, receipt_seq = "native_accepted", state.command_seq
            state = replace(state, phase="running", native_start_ms=matches[0].firmware_ms)
        elif acks:
            event = event or "unmatched_ack_ignored"
    elif acks:
        event = event or "nonpending_ack_ignored"

    if state.phase == "running":
        plan = state.plan
        segment = plan.segments[state.index]
        last = state.index == len(plan.segments) - 1
        due = state.start_ms + (plan.segments[state.index + 1].start_ms if not last else 0)
        deadline_ns = state.start_ms * MS_NS + plan.original.end_ns + plan.tolerances.slack_ns
        terminal = (fresh is not None and fresh.ready
                    and fresh.firmware_ms >= state.native_start_ms + segment.applied_ms
                    and close(fresh.ref, segment.target, (REFERENCE_MATCH_RAD,) * len(ZERO)))
        if last:
            terminal_knot = plan.original.knots[-1]
            if now * MS_NS > deadline_ns and (fresh is None or fresh.firmware_ms * MS_NS > deadline_ns or not terminal):
                return latch(state, now, "goal_deadline_exceeded")
            if (terminal and close(fresh.q, terminal_knot.q, plan.tolerances.goal_q)
                    and close(fresh.qd, terminal_knot.v or ZERO, plan.tolerances.goal_v)
                    and close(fresh.qd, ZERO, (REST_RAD_S,) * len(ZERO))):
                return Decision(replace(state, phase="idle", plan=None, command_seq=None),
                                "complete", receipt_seq=state.command_seq)
            if now * MS_NS > deadline_ns:
                return latch(state, now, "goal_deadline_exceeded")
        elif now >= due:
            if now != due or not terminal:
                return latch(state, now, "intersegment_deadline_or_not_idle")
            state = replace(state, phase="waiting", index=state.index + 1)

    if state.phase == "waiting":
        segment = state.plan.segments[state.index]
        due = state.start_ms + segment.start_ms
        if now >= due:
            entry = state.plan.shaped.knots[0].q if state.index == 0 else state.plan.segments[state.index - 1].target
            aligned = fresh is not None and fresh.ready and close(fresh.ref, entry, (REFERENCE_MATCH_RAD,) * len(ZERO))
            if state.index == 0:
                aligned = (aligned and close(fresh.q, state.plan.original.knots[0].q, state.plan.tolerances.goal_q)
                           and close(fresh.qd, ZERO, (REST_RAD_S,) * len(ZERO)))
            if now != due or not aligned or state.seq >= UINT32_MAX - 1 or now <= state.last_tx_ms:
                if state.index:
                    state = replace(state, phase="running")
                return latch(state, now, "dispatch_deadline_or_start_interlock")
            payload = wire.p_move_joint(segment.target, segment.requested_ms / 1000.)
            pending = replace(state, phase="ack", command_seq=state.seq + 1, dispatched_ms=now)
            return emit(pending, now, wire.CMD_MOVE_JOINT, payload, "dispatch")

    if poll and state.seq < UINT32_MAX - 1:
        query = emit(state, now, wire.CMD_STATUS, b"", event)
        return replace(query, receipt_seq=receipt_seq)
    return Decision(state, event, receipt_seq=receipt_seq)
