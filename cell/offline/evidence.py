"""Independently score terminal evidence, per-tick limits and sampled geometry."""

import json
from pathlib import Path

import numpy as np

import run_cell as cell

BEST = -1.
REPRESENTATIVE = {"N002", "N082", "N162", "N242", "N322", "F001", "F026", "F051", "F076"}


def limits_evidence(run, bounds, actual, ref, speed, ref_speed, torque, applied):
    def count(mask):
        return int(np.sum(np.any(mask, axis=1)))

    hw = run.plant.model.jnt_range
    joint = count((actual < hw[:, 0]) | (actual > hw[:, 1]) | (ref < bounds[:, 0]) | (ref > bounds[:, 1]))
    soft_actual = count((actual < bounds[:, 0]) | (actual > bounds[:, 1]))
    velocity = count((abs(speed) > run.fw.vel_max) | (abs(ref_speed) > run.fw.vel_max))
    torque_bad = count((abs(torque) > run.fw.tau_max) | (abs(applied) > run.fw.tau_max))
    nonfinite = count(~np.isfinite(np.column_stack((actual, ref, speed, ref_speed, torque, applied))))
    return dict(joint_violations=joint, measured_soft_excursions=soft_actual, velocity_violations=velocity,
                torque_violations=torque_bad, nonfinite_ticks=nonfinite,
                peak_speed_fraction=float(max(np.max(abs(speed) / run.fw.vel_max), np.max(abs(ref_speed) / run.fw.vel_max))),
                peak_torque_fraction=float(max(np.max(abs(torque) / run.fw.tau_max), np.max(abs(applied) / run.fw.tau_max))))


def phase_metrics(errors, phases, masses):
    result = {}
    for phase in dict.fromkeys(phases):
        if phase in {"idle", "startup"}:
            continue
        for mass in set(masses[phases == phase]):
            selected = (phases == phase) & (masses == mass)
            result[f"{phase}/{mass:g}kg"] = errors[selected].max(axis=0).tolist()
    return result


def fault_evidence(run, kind, torque, applied):
    fil, codec = cell.fil, cell.codec
    injected = run.marks.get("injection")
    returned = run.marks.get("link_or_switch_return")
    if injected is None:
        return dict(native_fault_pass=False)
    ticks = run.col("t_ms").astype(int)
    states, phase, reasons = map(run.col, ("state", "fault_phase", "reason"))
    fault_ticks = ticks[states == fil.ST_FAULT]
    trip = int(fault_ticks[0]) if len(fault_ticks) else None
    sent = run.host.sent
    last = max((tick for tick in sent if tick < injected), default=-1)
    reaction = None if trip is None else trip - (injected if kind == "estop" else last)
    reason = fil.RSN_ESTOP if kind == "estop" else fil.RSN_HOST_LOSS
    terminal = fil.PH_OFF if kind == "estop" else fil.PH_BRAKED
    silent = sum(len(frames) for tick, frames in sent.items() if injected <= tick < (returned or run.k))
    event = next(event for event in run.events if event["what"] == "injection")
    statuses = run.host.statuses
    tail = [(tick, status) for tick, status in statuses.items() if trip is not None and tick > trip]
    acks = [ack for tick, frames in run.host.received.items() if trip is not None and tick >= trip for ack in frames]
    motion_acks = [ack for ack in acks if ack["msg"] in cell.MOTION]
    accepted = sum(ack["code"] == 0 for ack in motion_acks)
    queued = [ack for frames in run.host.received.values() for ack in frames if ack["seq"] == event["queued_seq"]]
    queue_flushed = bool(len(queued) == 1 and queued[0]["code"] == 0 and tail
                         and tail[-1][1]["depth"] == 0 and all(status["depth"] <= 1 for _, status in tail))
    resets = sum(frame["msg"] == codec.CMD_ARM and frame["payload"] == "02"
                 for frames in sent.values() for frame in frames)
    same_tick_inhibit = bool(np.all(torque[injected:] == 0) and np.all(applied[injected:] == 0))
    terminal_ticks = ticks[(phase == terminal) & (states == fil.ST_FAULT)]
    first_terminal = int(terminal_ticks[0]) if len(terminal_ticks) else None
    brake = run.first_tick((ticks >= injected) & (run.col("brake_engaged") == run.brakes.fitted))
    brake_cmd = run.first_tick((ticks >= injected) & (run.col("brake_release") == 0))
    brake_ok = (brake is not None and brake_cmd is not None and brake == brake_cmd + run.fw.engage_ms
                and np.all(run.col("brake_engaged")[brake:] == run.brakes.fitted))
    latched = bool(trip is not None and np.all(states[trip:] == fil.ST_FAULT) and np.all(reasons[trip:] == reason))
    safe_tail = bool(first_terminal is not None and np.all(phase[first_terminal:] == terminal)
                     and np.all(torque[first_terminal:] == 0) and np.all(applied[first_terminal + 1:] == 0))
    timing = (reaction == 0 and same_tick_inhibit if kind == "estop" else
              reaction is not None and 150 < reaction <= 152 and silent == 0
              and returned is not None and returned - injected == cell.SILENCE_MS
              and event["last_heartbeat_ms"] == last)
    native_pass = bool(timing and queue_flushed and accepted == 0 and resets == 0 and len(motion_acks) == 2
                       and all(ack["code"] == 2 for ack in motion_acks) and brake_ok and latched and safe_tail
                       and "fault_end" in run.marks)
    return dict(native_fault_pass=native_pass, injection_ms=injected, return_ms=returned, trip_ms=trip,
                native_reason=codec.REASON_NAMES.get(int(reasons[trip])) if trip is not None else None,
                terminal_phase=fil.PHASE_NAMES[int(phase[-1])], reaction_ms=reaction,
                brake_cmd_ms=brake_cmd, brake_engaged_ms=brake, same_tick_inhibit=same_tick_inhibit,
                queue_flushed=queue_flushed, post_latch_motion_accepted=accepted, post_latch_motion_nacks=len(motion_acks),
                reset_frames=resets, frames_in_fault_window=silent, terminal_latched=latched and safe_tail,
                last_pre_injection_frame_ms=last, queued_seq=event["queued_seq"])


def retain(run, row, phases, final_sample, geometry_samples, output):
    global BEST
    peak = row.get("peak_tracking_mrad")
    best = peak is not None and peak > BEST
    if best:
        BEST = peak
    if not (best or run.name in REPRESENTATIVE or row.get("injection")):
        return
    base = Path(output) / "traces" / run.name
    base.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(base.with_suffix(".npz"), ticks=np.vstack((run.arr, final_sample)),
                        columns=np.asarray(run.COLS), phase=phases, geometry=np.asarray(geometry_samples),
                        geometry_columns=("tick_ms", "ref_table_mm", "ref_self_mm", "actual_table_mm", "actual_self_mm"))
    base.with_suffix(".json").write_text(json.dumps(dict(provenance=cell.PROVENANCE, events=run.events, marks=run.marks,
                                                       wire_tx=run.host.sent, acks=run.host.received,
                                                       statuses=run.host.statuses), allow_nan=False) + "\n")
    row["trace"] = f"traces/{run.name}"


def score(run, case, identity, route, detected, reason, audit, bounds, geometry, injection, output):
    fil, codec = cell.fil, cell.codec
    data = run.plant.data
    ref, ref_speed = run.fw.ref()
    actual = np.vstack((run.cols("q"), data.qpos))
    ref = np.vstack((run.cols("qref"), ref))
    speed = np.vstack((run.cols("qd"), data.qvel))
    ref_speed = np.vstack((run.cols("qdref"), ref_speed))
    torque = np.vstack((run.cols("tau_cmd"), run.cols("tau_cmd")[-1]))
    applied = np.vstack((run.cols("tau_applied"), data.ctrl))
    phases = np.asarray([*run.phases, run.phase])
    masses = np.r_[run.col("plant_payload_kg"), run.plant.payload_kg]
    row = dict(provenance=cell.PROVENANCE, case_id=identity, parent_id=case["case_id"] if injection else case["pair_id"],
               stratum=case["stratum"], group="native_fault" if injection else case["group"],
               camera_fault=case["fault"]["kind"] if case["fault"] else None, injection=injection,
               task_mass_kg=case["payload_kg"], detected=detected, status="ran", reason=run.host.error or reason,
               firmware_faulted=bool(np.any(run.col("state") == fil.ST_FAULT)),
               ticks=len(actual), mujoco_warnings=run.mj_warnings, wire_errors=run.host.deframer.errors,
               **audit, **limits_evidence(run, bounds, actual, ref, speed, ref_speed, torque, applied))
    sampled = []
    indices = sorted({*range(0, run.k, cell.GEOMETRY_TICKS), run.k, *run.marks.values(),
                      *(event["t_ms"] for event in run.events if event["what"] in {"complete", "attach", "detach"})})
    for tick in indices:
        if np.isfinite(actual[tick]).all() and np.isfinite(ref[tick]).all():
            sampled.append([tick, *(1000 * number for number in (*geometry.sample(ref[tick]), *geometry.sample(actual[tick])))])
    row.update(geometry_samples=len(sampled), geometry_missing=len(indices) - len(sampled),
               sampled_table_min_mm=min((min(sample[1], sample[3]) for sample in sampled), default=None),
               sampled_self_collisions=sum(min(sample[2], sample[4]) <= 0 for sample in sampled))
    error = abs(actual - ref) * 1000
    motion_samples = ~np.isin(phases, ("idle", "startup"))
    if np.any(motion_samples) and np.isfinite(error[motion_samples]).all():
        ticks = np.flatnonzero(motion_samples)
        index, joint = np.unravel_index(np.argmax(error[ticks]), error[ticks].shape)
        tick = ticks[index]
        row.update(peak_tracking_mrad=float(error[tick, joint]), peak_tick_ms=int(tick), peak_joint=cell.JOINT_NAMES[joint],
                   peak_phase=str(phases[tick]), peak_sim_mass_kg=float(masses[tick]),
                   phase_joint_tracking_mrad=phase_metrics(error, phases, masses))
    outbound = [frame for frames in run.host.sent.values() for frame in frames]
    motions = [frame for frame in outbound if frame["msg"] in cell.MOTION]
    complete = [event for event in run.events if event["what"] == "complete"]
    duration = [event for event in run.events if event["what"] == "applied_duration"]
    attaches = [event for event in run.events if event["what"] == "attach"]
    detaches = [event for event in run.events if event["what"] == "detach"]
    row.update(motion_frames=len(motions), measured_completions=len(complete), matched_duration_acks=len(duration),
               planned_moves=len(route), attach_events=len(attaches), release_events=len(detaches),
               terminal_sim_mass_kg=float(run.plant.payload_kg))
    if len(detaches) == 1:
        release = detaches[0]
        row.update(placement_mm=float(np.linalg.norm(np.asarray(release["cube_pose"])[:3, 3] - cell.planner.PLACE) * 1000),
                   tool_error_mm=float(np.linalg.norm(np.asarray(release["tool_pose"])[:3, 3] - cell.planner.PLACE) * 1000))
    if "cycle_end" in run.marks:
        row.update(cycle_s=(run.marks["cycle_end"] - run.marks["cycle_start"]) / 1000,
                   home_error_mrad=float(np.max(abs(actual[-1] - cell.fil.HOME_Q)) * 1000))
    row["full_cycle"] = bool("cycle_end" in run.marks and len(route) + 1 == len(complete) == len(motions)
                             and len(complete) == len(duration) + 1 and len(attaches) == len(detaches) == 1
                             and complete[-1]["phase"] == "return_home" and not row["firmware_faulted"]
                             and not run.host.error and not row["mujoco_warnings"] and not row["wire_errors"])
    row["camera_hold_pass"] = bool(case["fault"] and "hold" in run.marks and not detected and not motions and outbound
                                   and all(frame["msg"] == codec.CMD_STATUS for frame in outbound)
                                   and np.all(run.col("state") == fil.ST_IDLE) and np.all(torque == 0)
                                   and np.all(applied == 0) and not np.any(masses) and np.all(actual == actual[0])
                                   and bool(run.host.statuses) and all(status["depth"] == 0 and not status["flags"] & codec.FLAG_TORQUE_EN
                                                                       for status in run.host.statuses.values()))
    if injection:
        row.update(fault_evidence(run, injection, torque, applied))
    final = run.arr[-1].copy()
    final[run.COLS.index("t_ms")] = run.k
    for prefix, values in (("q", actual[-1]), ("qd", speed[-1]), ("qref", ref[-1]), ("qdref", ref_speed[-1]),
                           ("tau_cmd", torque[-1]), ("tau_applied", applied[-1])):
        for index, value in enumerate(values):
            final[run.COLS.index(f"{prefix}{index}")] = value
    tool = cell.measure_tool(run.plant)[:3, 3]
    ref_tool = fil.kin.fk(ref[-1])[:3]
    final[[run.COLS.index(name) for name in ("tool_x", "tool_y", "tool_z", "ref_x", "ref_y", "ref_z", "tool_err_mm")]] = (
        *tool, *ref_tool, 1000 * np.linalg.norm(tool - ref_tool))
    final[run.COLS.index("plant_payload_kg")] = masses[-1]
    retain(run, row, phases, final, sampled, output)
    return row
