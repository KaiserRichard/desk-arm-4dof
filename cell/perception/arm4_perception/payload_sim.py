"""Simulation adapter and instrumentation. The actuator is not a sensor."""
from dataclasses import dataclass
from math import isfinite

import mujoco
import numpy as np

from a2.control import Mode, State, reference_violation
from . import control_rev as ctrl, payload_interlock as protocol
from .grasp_planner import PLACE, hold_reference
from .scene import CUBE_CORNERS, apply
from scipy.spatial.transform import Rotation

HOLD_TICKS = 200
EPS = 1e-12


@dataclass(frozen=True, slots=True)
class Plant:
    mass: float
    com: tuple = (0., 0., 0.)


@dataclass(frozen=True, slots=True)
class Transport:
    attach: int = 0
    release: int = 0
    scenario: str = ""


class SyntheticActuator:
    """Plant-side grasp weld for a dynamic, contact-capable cube."""

    def __init__(self, scene, plant):
        self.scene, self.plant = scene, plant
        self.relative = self.released = None
        self.seq = 0
        self.gap_mm = None

    @property
    def mass(self):
        return self.plant.mass if self.relative is not None else 0.

    def commit(self, request, tick, speed, permit=True):
        scene = self.scene
        failed = protocol.Receipt(request, tick, protocol.Status.NOT_COMMITTED)
        if request.seq != self.seq + 1 or not 0 < tick - request.tick <= protocol.MAX_AGE:
            return failed
        self.seq = request.seq
        if not permit or speed > protocol.EDGE_SPEED:
            return failed
        if request.edge is protocol.Edge.ATTACH:
            if self.relative is not None or self.mass != 0 or request.load not in (protocol.Load.LIGHT, protocol.Load.HEAVY):
                return failed
            relative = np.linalg.inv(scene.gripper_pose) @ scene.cube_pose
            tool_relative = np.linalg.inv(scene.tool_pose) @ scene.cube_pose
            gap = scene.half_gap - float(np.max(abs(apply(tool_relative, CUBE_CORNERS)[:, 1])))
            self.gap_mm = gap * 1000
            if gap <= 0 or np.linalg.norm(tool_relative[:3, 3]) > .008:
                return failed
            equality = scene.cube_eq
            scene.model.eq_data[equality, 3:6] = relative[:3, 3]
            scene.model.eq_data[equality, 6:10] = Rotation.from_matrix(
                relative[:3, :3]).as_quat(scalar_first=True)
            scene.data.eq_active[equality] = 1
            mujoco.mj_forward(scene.model, scene.data)
            self.relative = relative
            if not scene.data.eq_active[equality]:
                raise RuntimeError("synthetic attach postcondition failed")
        else:
            if request.edge is not protocol.Edge.RELEASE or self.relative is None or self.mass <= 0 or request.load is not protocol.Load.UNLOADED:
                return failed
            self.released = scene.cube_pose
            scene.data.eq_active[scene.cube_eq] = 0
            mujoco.mj_forward(scene.model, scene.data)
            self.relative = None
            if self.mass != 0.:
                raise RuntimeError("synthetic release postcondition failed")
        return protocol.Receipt(request, tick, protocol.Status.COMMITTED)


def _slot(label, final):
    if label == "grasp_dwell":
        return protocol.Slot.ATTACH_DWELL
    if label == "place_dwell":
        return protocol.Slot.RELEASE_DWELL
    if label in ("lift", "pre_place", "place"):
        return protocol.Slot.CARRY
    if label == "retreat":
        return protocol.Slot.END if final else protocol.Slot.RETREAT
    return protocol.Slot.PICK


VIOLATIONS = ("joint", "velocity", "torque", "unsafe", "penetration", "premature", "unconfirmed", "duplicate_reset",
              "uncommanded", "auto_rearm", "wait_ref")


def execute(scene, plan, load, plant, transport, params, *, perception_fault="", full_trace=False):
    act = SyntheticActuator(scene, plant)
    state, memory = protocol.Memory(), ctrl.Memory(payload_command=protocol.Load.UNLOADED.value)
    data, model = scene.data, scene.model
    box = np.asarray(params.limits.position)
    speeds, torques = map(np.asarray, (params.limits.velocity, params.limits.torque))
    counters = dict.fromkeys(VIOLATIONS, 0)
    scenario = transport.scenario
    trace, pose_trace = [], []
    route = tick = 0
    clips = commits = resets = duplicates = extensions = dwell_samples = hold_steps = 0
    attach_extension = release_extension = 0
    hold_tick = None
    peak = drift = edge_speed = torque_ratio = velocity_ratio = 0.
    peak_info = ()
    clearance = cube_clearance = hold_clearance = hold_cube_clearance = float("inf")
    planned_clearance = None if plan is None else plan.minimum_clearance * 1000
    queue = None
    deliveries = {}
    attach_receipt = None
    previous_mass = act.mass
    previous_confirmed = state.confirmed
    previous_wait_reference = None
    entry_ref = hold_reference(data.qpos[:4])
    refs = [] if plan is None else [plan.reference(index) for index in range(len(plan.q))]
    scene.set_cube_inertial(max(plant.mass, .001), plant.com)
    last_route = len(refs) - 1
    carry_fault_index = None
    if scenario == "mid_carry" and plan is not None:
        carry_fault_index = plan.labels.index("pre_place") + plan.labels.count("pre_place") // 2
    expected_edge = None
    terminal = False
    while tick <= len(refs) + 2 * protocol.WAIT_TIMEOUT + HOLD_TICKS + 10:
        mujoco.mj_kinematics(model, data)
        q, qd = tuple(data.qpos[:4]), tuple(data.qvel[:4])
        speed = max(map(abs, qd))
        corner = scene.clearance()
        clearance = min(clearance, corner)
        fault = perception_fault if tick == 0 else ""
        issued, committed = None, None
        receipt = deliveries.pop(tick, None)
        operator = protocol.Operator.ARM if tick == 0 else protocol.Operator.START if tick == 1 else None
        if hold_tick is not None:
            operator = {1: protocol.Operator.RESET, 2: protocol.Operator.ARM, 3: protocol.Operator.START}.get(tick - hold_tick)
        active = tick >= 2 and hold_tick is None and plan is not None
        label = plan.labels[route] if active else "hold" if hold_tick is not None else "arm"
        ref = refs[route] if active else entry_ref
        slot = _slot(label, route == last_route) if active else None
        stationary = not any(ref.qd) and not any(ref.qdd)
        trigger, assignment = False, None
        at_edge = active and route in (plan.attach_index, plan.release_index)
        if at_edge and state.phase in (protocol.Phase.PICK, protocol.Phase.CARRY):
            expected_edge = protocol.Edge.ATTACH if slot is protocol.Slot.ATTACH_DWELL else protocol.Edge.RELEASE
            omitted = scenario == "omitted_attach" and expected_edge is protocol.Edge.ATTACH
            ready = (state.dwell_since is not None and tick - state.dwell_since >= protocol.DWELL_TICKS
                     and speed <= protocol.EDGE_SPEED)
            trigger = not omitted and (ready or extensions >= protocol.WAIT_TIMEOUT)
            if trigger and expected_edge is protocol.Edge.ATTACH:
                assignment = protocol.Assignment(load, tick)
                if scenario == "stale_class":
                    assignment = protocol.Assignment(load, tick - protocol.MAX_AGE - 1)
                elif scenario == "bool_class":
                    assignment = protocol.Assignment(False, tick)
                elif scenario == "malformed_class":
                    assignment = protocol.Assignment("heavy", tick)
        if active and route == carry_fault_index:
            fault = "injected mid-carry fault"
        joints_bad = any(value < low or value > high for value, (low, high) in zip(q, box))
        velocity_bad = any(abs(value) > limit for value, limit in zip(qd, speeds))
        invalid = not all(map(isfinite, q + qd)) or joints_bad or velocity_bad or corner < 0
        if invalid:
            fault = "invalid measured plant state"
        if active and reference_violation(ref, params.limits):
            counters["unsafe"] += 1
            fault = "invalid route reference"
        if queue is not None:
            request = queue
            queue = None
            edge_name = request.edge.value
            if not fault and scenario != "missing_" + edge_name:
                outcome = act.commit(request, tick, speed, permit=scenario != "refused_" + edge_name)
                if outcome.status is protocol.Status.COMMITTED:
                    committed = outcome
                    commits += 1
                    edge_speed = max(edge_speed, speed)
                if request.edge is protocol.Edge.ATTACH:
                    attach_receipt = outcome
                delay = transport.attach if request.edge is protocol.Edge.ATTACH else transport.release
                if scenario == "late_" + edge_name:
                    delay = protocol.WAIT_TIMEOUT + 1
                if scenario != "lost_" + edge_name:
                    if delay == 0:
                        receipt = outcome
                    else:
                        deliveries[tick + delay] = outcome
                if scenario == "duplicate_" + edge_name:
                    deliveries[tick + delay + 1] = outcome
                if scenario == "contradictory_attach" and request.edge is protocol.Edge.ATTACH:
                    deliveries[tick + delay + 1] = protocol.Receipt(request, tick, protocol.Status.NOT_COMMITTED)
                if scenario == "reordered_release" and request.edge is protocol.Edge.RELEASE:
                    receipt = attach_receipt
                if scenario == "fault_with_ack" and request.edge is protocol.Edge.ATTACH:
                    if delay == 0:
                        fault = "simultaneous fault and ACK"
            expected_edge = None
        sample = protocol.Sample(tick, q, speed, slot, stationary, trigger, assignment, receipt, fault, operator)
        decision = protocol.step(state, sample)
        issued = decision.request
        if issued is not None:
            queue = issued
        old_phase, state = state.phase, decision.memory
        holding = state.phase is protocol.Phase.HOLD
        if decision.abort:
            queue = None
            hold_tick = tick
        if holding:
            ref = hold_reference(state.hold_q)
        elif not decision.motion and not (active and slot in (protocol.Slot.ATTACH_DWELL, protocol.Slot.RELEASE_DWELL)):
            ref = entry_ref
        if old_phase in (protocol.Phase.WAIT_ATTACH, protocol.Phase.WAIT_RELEASE) and not holding:
            counters["wait_ref"] += int(ref != previous_wait_reference or decision.motion)
        previous_wait_reference = ref
        integral_before = memory.integral
        if decision.load_edge is not None:
            resets += 1
            memory = ctrl.Memory(payload_command=state.confirmed.value)
        if holding:
            output = ctrl.step(memory, State(q, qd, Mode.RUN), ref, state.confirmed.value, params, ctrl.Action.HOLD)
        else:
            output = ctrl.step(memory, State(q, qd, Mode.RUN), ref, state.confirmed.value, params)
            memory = output.memory
        command, raw = output.torque, output.raw
        finite = all(map(isfinite, command))
        counters["unsafe"] += int(not output.valid or not finite)
        torque_bad = any(abs(value) > limit for value, limit in zip(command, torques))
        counters["torque"] += int(torque_bad)
        clipped = command != raw
        clips += int(clipped)
        data.ctrl[:] = command if finite and not torque_bad else ctrl.ZERO
        cube = scene.cube_pose
        cube_corner = None if cube is None else float(np.min(apply(cube, CUBE_CORNERS)[:, 2]))
        if cube is not None:
            pose_trace.append(dict(
                tick_ms=tick, plan_tick=route, label=label, phase_from=old_phase.value,
                phase_to=state.phase.value, actual_kg=act.mass, confirmed_kg=state.confirmed.value,
                uncertain=state.uncertain, clipped=clipped,
                arm_corner_mm=corner * 1000, cube_corner_mm=cube_corner * 1000,
                error_mrad=max(abs(value - target) for value, target in zip(q, ref.q)) * 1000,
                cube_x_m=float(cube[0, 3]), cube_y_m=float(cube[1, 3]), cube_z_m=float(cube[2, 3]),
                cube_qw=float(Rotation.from_matrix(cube[:3, :3]).as_quat(scalar_first=True)[0]),
                cube_qx=float(Rotation.from_matrix(cube[:3, :3]).as_quat(scalar_first=True)[1]),
                cube_qy=float(Rotation.from_matrix(cube[:3, :3]).as_quat(scalar_first=True)[2]),
                cube_qz=float(Rotation.from_matrix(cube[:3, :3]).as_quat(scalar_first=True)[3])))
        if cube_corner is not None:
            cube_clearance = min(cube_clearance, cube_corner)
        if holding:
            drift = max(drift, max(abs(value - target) for value, target in zip(q, state.hold_q)))
            hold_clearance = min(hold_clearance, corner)
            if cube_corner is not None:
                hold_cube_clearance = min(hold_cube_clearance, cube_corner)
        errors = tuple(abs(value - target) for value, target in zip(q, ref.q))
        error = max(errors)
        if error > peak:
            peak, peak_info = error, (tick, route, label, errors.index(error))
        velocity_ratio = max(velocity_ratio, max(abs(value) / limit for value, limit in zip(qd, speeds)))
        torque_ratio = max(torque_ratio, max(abs(value) / limit for value, limit in zip(command, torques)))
        counters["joint"] += int(joints_bad)
        counters["velocity"] += int(velocity_bad)
        counters["penetration"] += int(corner < -EPS)
        counters["premature"] += int(decision.motion and ((slot is protocol.Slot.CARRY and state.confirmed is protocol.Load.UNLOADED)
                                             or (slot in (protocol.Slot.RETREAT, protocol.Slot.END) and state.confirmed is not protocol.Load.UNLOADED)))
        counters["unconfirmed"] += int((state.confirmed is not previous_confirmed) != (decision.load_edge is not None)
                                       or (decision.load_edge is not None and (receipt is None or receipt.status is not protocol.Status.COMMITTED)))
        counters["duplicate_reset"] += int(decision.duplicate and decision.load_edge is not None)
        counters["uncommanded"] += int((act.mass != previous_mass) != (committed is not None))
        counters["auto_rearm"] += int(hold_tick is not None and not holding)
        previous_mass, previous_confirmed = act.mass, state.confirmed
        duplicates += int(decision.duplicate)
        dwell = slot in (protocol.Slot.ATTACH_DWELL, protocol.Slot.RELEASE_DWELL)
        dwell_samples += int(dwell)
        if full_trace or dwell or holding or old_phase is not state.phase or receipt is not None or route == last_route:
            def packet(event):
                if event is None:
                    return ""
                req = event if isinstance(event, protocol.Request) else event.request
                return (req.seq, req.tick, req.edge.value, req.load.name) if event is req else (
                    req.seq, req.tick, req.edge.value, req.load.name, event.tick, event.status.value)

            trace.append(dict(provenance="[COMPUTED]", tick_ms=tick, plan_tick=route, label=label, phase_from=old_phase.value,
                              phase_to=state.phase.value, request=packet(issued), commit=packet(committed), receipt=packet(receipt),
                              task_assignment=assignment, measured_q=q, measured_qd=qd, ref_q=ref.q, ref_qd=ref.qd, ref_qdd=ref.qdd,
                              actual_kg=act.mass, confirmed_kg=state.confirmed.value, uncertain=state.uncertain,
                              integral_before=integral_before, integral_after=memory.integral,
                              reset=decision.load_edge is not None, duplicate=decision.duplicate, motion=decision.motion,
                              abort=decision.abort, operator=operator, reason=state.reason, torque=command, raw_torque=raw,
                              clipped=clipped, arm_corner_mm=corner * 1000, cube_corner_mm=None if cube_corner is None else cube_corner * 1000,
                              error_mrad=error * 1000, applied=False))
        recorded = bool(trace and trace[-1]["tick_ms"] == tick)
        if holding and tick - hold_tick == HOLD_TICKS:
            break
        if state.phase is protocol.Phase.DONE:
            terminal = True
            break
        if active and not holding:
            if not at_edge or decision.load_edge is not None or (scenario == "omitted_attach" and expected_edge is protocol.Edge.ATTACH):
                route += 1
            else:
                extensions += 1
                if slot is protocol.Slot.ATTACH_DWELL:
                    attach_extension += 1
                else:
                    release_extension += 1
        if recorded:
            trace[-1]["applied"] = True
        mujoco.mj_step(model, data)
        if any(abs(value) > limit for value, limit in zip(data.actuator_force, torques)):
            counters["torque"] += 1
        hold_steps += int(holding)
        tick += 1

    placed = None if act.released is None else float(np.linalg.norm(act.released[:3, 3] - PLACE) * 1000)
    def mm(value):
        return value * 1000 if isfinite(value) else None

    row = dict(provenance="[COMPUTED]", terminal=terminal, phase=state.phase.value, reason=state.reason, placement_mm=placed,
               success=terminal and placed is not None and placed <= 10, peak_mrad=peak * 1000, peak_info=peak_info,
               arm_corner_mm=clearance * 1000, planned_corner_mm=planned_clearance, cube_corner_mm=mm(cube_clearance),
               hold_arm_corner_mm=mm(hold_clearance), hold_cube_corner_mm=mm(hold_cube_clearance),
               gap_mm=act.gap_mm, velocity_ratio=velocity_ratio, torque_ratio=torque_ratio, clips=clips, commits=commits,
               resets=resets, duplicates=duplicates, extensions_ms=extensions, attach_extension_ms=attach_extension,
               release_extension_ms=release_extension, dwell_samples=dwell_samples, samples=tick + 1, edge_speed=edge_speed,
               hold_steps=hold_steps, hold_tick=hold_tick, drift_mrad=drift * 1000, actual_end_kg=act.mass,
               confirmed_end_kg=state.confirmed.value, uncertain=state.uncertain, **counters)
    return row, trace, pose_trace
