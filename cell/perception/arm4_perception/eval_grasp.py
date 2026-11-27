"""Offline calibration, detector scoring, and closed-loop MuJoCo benchmark."""
import argparse
import csv
from dataclasses import dataclass
from hashlib import sha256
from html import escape
from importlib.util import find_spec
import json
from pathlib import Path

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from a2.control import Mode, State, raw_torque, reference_violation, safety_transition, step as control_step, violation
from a2.trajectory import DT
from arm4.kin import fk
from arm4.model import JOINT_NAMES
from .calibration import calibration_samples, evaluate
from .camera_sim import Camera, Intrinsics, Noise
from .detector import detect
from .grasp_planner import (DWELL, PARK, PLACE, GraspMode, controller, hold_reference,
                            positive_ik, step, synthesize)
from .scene import CUBE_CORNERS, HALF_CUBE, ROOT, Scene, apply, transform
from . import control_rev
from .telemetry import Trace, torque_summary

SEED = 11025
TRIALS = 20
FRAMES = 3
FAULTS = ("miss", "partial", "spike", "depth_bias", "miss")
PROVENANCE = "[COMPUTED]"


@dataclass(frozen=True)
class Trial:
    index: int
    truth: np.ndarray
    mass: float


def trial_cases(seed=SEED, count=TRIALS):
    rng = np.random.default_rng(seed)
    for index in range(count):
        radius = rng.uniform(.16, .30)
        bearing = rng.uniform(-np.pi / 3, np.pi / 3)
        yaw = rng.uniform(-np.pi, np.pi)
        yield Trial(index + 1, transform([radius * np.cos(bearing), radius * np.sin(bearing), HALF_CUBE],
                                        Rotation.from_euler("z", yaw).as_matrix()), (.25, .50)[index % 2])


def observe(camera, rng, calibration, fault=None, audit=False):
    noise = Noise(extrinsic_audit=audit)
    rendered = None if audit else camera.render()
    frames = [camera.capture(rng, noise, fault if index == 0 else None, rendered) for index in range(FRAMES)]
    return calibration @ detect(frames, camera.intrinsics).T_cam_obj


def arm_state(data, params):
    initial = State(tuple(data.qpos), tuple(data.qvel))
    armed = safety_transition(Mode.IDLE, initial, params.limits, "arm")
    return safety_transition(armed, initial, params.limits, "start")


def execute(scene, plan, mass, params, *, revision=None, carry_command=None, trace=None):
    data, model = scene.data, scene.model
    mode = arm_state(data, params)
    attached = None
    released = None
    tracking, limit_events, unsafe, samples, switches = 0., 0, 0, 0, 0
    clearance, attach_gap, dwell_speed = np.inf, None, 0.
    peak_segment, peak_joint, peak_mass = None, None, None
    reason = ""
    limits = np.asarray(params.limits.position)
    memory, payload_command = control_rev.Memory(), 0. if revision is not None else .50
    try:
        for index in range(len(plan.q)):
            mujoco.mj_kinematics(model, data)
            corner_z = scene.clearance()
            clearance = min(clearance, corner_z)
            error = abs(data.qpos - plan.q[index])
            if trace is not None:
                trace.sample(plan.labels[index], error, float(np.minimum(data.qpos - limits[:, 0], limits[:, 1] - data.qpos).min()),
                             float(np.minimum(plan.q[index] - limits[:, 0], limits[:, 1] - plan.q[index]).min()),
                             float(model.body_mass[scene.payload_body]))
            joint = np.argmax(error)
            if error[joint] > tracking:
                tracking = float(error[joint])
                peak_segment, peak_joint = plan.labels[index], JOINT_NAMES[joint]
                peak_mass = float(model.body_mass[scene.payload_body])
            state = State(tuple(data.qpos), tuple(data.qvel), mode)
            limit_events += int(np.any(data.qpos < limits[:, 0]) or np.any(data.qpos > limits[:, 1]))
            requested = plan.reference(index)
            reason = violation(state, params.limits) or reference_violation(requested, params.limits)
            if reason or corner_z < 0 or mode != Mode.RUN:
                reason = reason or "unsafe plant state"
                break
            if index in (plan.attach_index, plan.release_index):
                dwell_speed = max(dwell_speed, float(np.max(abs(data.qvel))))
                if np.any(requested.qd) or dwell_speed > .02:
                    reason = "tool did not settle at stop"
                    break
            event = None
            if index == plan.attach_index:
                relative = np.linalg.inv(scene.tool_pose) @ scene.cube_pose
                corners = apply(relative, CUBE_CORNERS)
                attach_gap = scene.half_gap - float(np.max(abs(corners[:, 1])))
                if attach_gap <= 0 or np.linalg.norm(relative[:3, 3]) > .008:
                    reason = "cube not inside the simulated grasp envelope"
                    break
                attached = relative
                scene.set_payload(mass)
                if revision is not None:
                    payload_command = carry_command
                event = "attach"
                switches += 1
            if attached is not None:
                scene.set_cube(scene.tool_pose @ attached)
            if index == plan.release_index:
                if attached is None:
                    reason = "no cube to release"
                    break
                released = scene.tool_pose @ attached
                attached = None
                scene.set_payload(0.)
                if revision is not None:
                    payload_command = 0.
                event = "release"
                switches += 1
            if revision is None:
                command = control_step(state, requested, params)
                raw = raw_torque(state, requested, params) if trace is not None else command
                valid = True
            else:
                output = control_rev.step(memory, state, requested, payload_command, revision)
                command, raw, memory, valid = output.torque, output.raw, output.memory, output.valid
            if not valid or not np.isfinite(command).all():
                reason = "invalid torque request rejected"
                unsafe += 1
                break
            samples += 1
            applied = None
            if index < len(plan.q) - 1:
                data.ctrl[:] = command
                mujoco.mj_step(model, data)
                if trace is not None:
                    applied = data.qfrc_actuator.copy()
            if trace is not None:
                trace.command(plan.labels[index], raw, command, applied, payload_command, event)
    finally:
        data.ctrl[:] = 0
        if model.body_mass[scene.payload_body]:
            scene.set_payload(0.)
    placement = None if released is None else float(np.linalg.norm(released[:3, 3] - PLACE) * 1000)
    warnings = int(sum(item.number for item in data.warning))
    reason = reason or ("MuJoCo warning" if warnings else "")
    reason = reason or ("placement exceeds tolerance" if placement is not None and placement > 10 else "")
    return dict(success=not reason and placement is not None, reason=reason, placement_mm=placement,
                peak_tracking_mrad=tracking * 1000, peak_tracking_segment=peak_segment,
                peak_tracking_joint=peak_joint, peak_tracking_payload_kg=peak_mass,
                observed_clearance_mm=clearance * 1000,
                observed_finger_gap_mm=None if attach_gap is None else attach_gap * 1000,
                peak_dwell_speed_rad_s=dwell_speed, joint_limit_violations=limit_events,
                unsafe_commands=unsafe, control_samples=samples, payload_switches=switches,
                mujoco_warnings=warnings)


def safe_hold(scene, params, reason, requested=None, *, revision=None, torque_log=False):
    model, data = scene.model, scene.data
    hold = hold_reference(data.qpos)
    mode = arm_state(data, params)
    decision = step(GraspMode.READY, hold, requested, params.limits, scene.clearance() >= .005)
    unsafe = 0
    sent = 0
    drift, clearance = 0., scene.clearance()
    memory = control_rev.Memory()
    torques = []
    for _ in range(round(DWELL / DT)):
        state = State(tuple(data.qpos), tuple(data.qvel), mode)
        command, raw = None, None
        if decision.reference is not None and decision.mode == GraspMode.HOLD:
            if revision is None:
                command = control_step(state, decision.reference, params)
                if torque_log and not violation(state, params.limits):
                    raw = raw_torque(state, decision.reference, params)
            else:
                output = control_rev.step(memory, state, decision.reference, 0., revision, control_rev.Action.HOLD)
                memory = output.memory
                if output.valid:
                    command, raw = output.torque, output.raw
        if (decision.mode != GraspMode.HOLD or command is None or not np.isfinite(command).all()
                or np.any(abs(np.asarray(command)) > params.limits.torque)
                or violation(state, params.limits) or reference_violation(decision.reference, params.limits)
                or scene.clearance() < 0):
            unsafe += 1
            break
        data.ctrl[:] = command
        mujoco.mj_step(model, data)
        if torque_log:
            torques.append(("HOLD", raw, command, data.qfrc_actuator.copy()))
        mujoco.mj_kinematics(model, data)
        sent += 1
        drift = max(drift, float(np.max(abs(data.qpos - hold.q))))
        clearance = min(clearance, scene.clearance())
    unsafe += int(bool(violation(State(tuple(data.qpos), tuple(data.qvel), mode), params.limits) or clearance < 0))
    data.ctrl[:] = 0
    result = dict(mode=decision.mode.value, reason=reason, unsafe_commands=unsafe, hold_samples=sent,
                  peak_hold_drift_mrad=drift * 1000, hold_clearance_mm=clearance * 1000,
                  payload_switches=0, result="NO_GRASP" if decision.mode == GraspMode.HOLD else "UNEXPECTED_ACCEPT")
    if torque_log:
        result.update(torque=torque_summary(torques), final_control_zero=not np.any(data.ctrl))
    return result


def tracking_audit(duration=1.):
    """Isolate load mismatch with the same frozen control law at a fixed park reference."""
    params, parked = controller(), positive_ik(PARK)
    ref = hold_reference(parked)
    results = {"provenance": PROVENANCE, "duration_s": duration, "cases": []}
    for mass in (0., .25, .50):
        scene = Scene()
        scene.configure(parked, transform(PLACE, np.eye(3)))
        scene.set_payload(mass)
        data, model = scene.data, scene.model
        mode = arm_state(data, params)
        for _ in range(round(duration / DT)):
            data.ctrl[:] = control_step(State(tuple(data.qpos), tuple(data.qvel), mode), ref, params)
            mujoco.mj_step(model, data)
        results["cases"].append(dict(payload_kg=mass, signed_tracking_mrad=dict(zip(JOINT_NAMES, (data.qpos - parked) * 1000)),
                                     peak_terminal_tracking_mrad=float(np.max(abs(data.qpos - parked)) * 1000),
                                     terminal_speed_rad_s=float(np.max(abs(data.qvel)))))
    return results


def calibrated():
    calibration_scene = Scene()
    intrinsics = Intrinsics()
    samples = calibration_samples(calibration_scene, intrinsics)
    truth = calibration_scene.camera_pose
    tool_poses = np.asarray([fk(sample.joints) for sample in samples])
    return dict(provenance=PROVENANCE, pose_count=len(samples), T_base_cam_truth=truth.tolist(),
                min_visibility_cosine=min(sample.view_cosine for sample in samples),
                min_calibration_clearance_mm=min(sample.clearance for sample in samples) * 1000,
                tool_radius_range_m=[float(np.linalg.norm(tool_poses[:, :2], axis=1).min()),
                                     float(np.linalg.norm(tool_poses[:, :2], axis=1).max())],
                tool_height_range_m=[float(tool_poses[:, 2].min()), float(tool_poses[:, 2].max())],
                joint_poses_rad=[sample.joints.tolist() for sample in samples],
                noise_free=evaluate(samples, intrinsics, truth, 0.),
                noisy=evaluate(samples, intrinsics, truth, .5))


def benchmark(camera, estimate, count=TRIALS, run_motion=True, seed=SEED, audit=False, *, revised=False, telemetry=None):
    scene = camera.scene
    rng = np.random.default_rng(seed + 1)
    params, park = controller(), positive_ik(PARK)
    revision = control_rev.settings(params.limits) if revised else None
    poses, trials, stress = [], [], []
    for case in trial_cases(seed, count):
        mujoco.mj_resetData(scene.model, scene.data)
        scene.configure(park, case.truth)
        summary = dict(provenance=PROVENANCE, trial=case.index, camera_backend=camera.backend,
                       x_m=case.truth[0, 3], y_m=case.truth[1, 3], payload_kg=case.mass)
        pose = dict(**summary, status="ok", estimate_x_m=None, estimate_y_m=None, estimate_z_m=None,
                    dx_mm=None, dy_mm=None, dz_mm=None, position_mm=None, yaw_error_deg=None, reason="")
        row = dict(**summary, accepted=False, success=False, reason="", placement_mm=None, peak_tracking_mrad=None,
                   peak_tracking_segment=None, peak_tracking_joint=None, peak_tracking_payload_kg=None,
                   planned_clearance_mm=None, minimum_sigma=None, planned_finger_gap_mm=None, transit_height_mm=None,
                   observed_clearance_mm=None, observed_finger_gap_mm=None, peak_dwell_speed_rad_s=None,
                   joint_limit_violations=0, unsafe_commands=0, control_samples=0, payload_switches=0, mujoco_warnings=0)
        try:
            detected = observe(camera, rng, estimate, audit=audit)
        except ValueError as error:
            pose.update(status="NO_GRASP", reason=str(error))
            if run_motion:
                stopped = safe_hold(scene, params, str(error), revision=revision)
                row.update(reason=str(error), unsafe_commands=stopped["unsafe_commands"])
        else:
            delta = (detected[:3, 3] - case.truth[:3, 3]) * 1000
            yaw = np.arctan2(detected[1, 0], detected[0, 0]) - np.arctan2(case.truth[1, 0], case.truth[0, 0])
            pose.update(zip(("estimate_x_m", "estimate_y_m", "estimate_z_m"), detected[:3, 3]))
            pose.update(dx_mm=delta[0], dy_mm=delta[1], dz_mm=delta[2], position_mm=float(np.linalg.norm(delta)),
                        yaw_error_deg=float(np.rad2deg(abs(np.arctan2(np.sin(yaw), np.cos(yaw))))))
            if run_motion:
                try:
                    plan = synthesize(detected, params)
                except ValueError as error:
                    stopped = safe_hold(scene, params, str(error), revision=revision)
                    row.update(reason=str(error), unsafe_commands=stopped["unsafe_commands"])
                else:
                    decision = step(GraspMode.READY, hold_reference(park), plan.reference(0),
                                    params.limits, scene.clearance() >= .005)
                    if decision.mode != GraspMode.EXECUTE:
                        row.update(reason="plan interlock refused to arm")
                    else:
                        trace = Trace() if telemetry is not None else None
                        carry_command = control_rev.COMMANDED_LOADS[1:][(case.index - 1) % 2] if revised else None
                        row.update(execute(scene, plan, case.mass, params, revision=revision,
                                           carry_command=carry_command, trace=trace), accepted=True,
                                   planned_clearance_mm=plan.minimum_clearance * 1000, minimum_sigma=plan.minimum_sigma,
                                   planned_finger_gap_mm=plan.minimum_finger_gap * 1000,
                                   transit_height_mm=plan.minimum_transit_z * 1000)
                        if trace is not None:
                            telemetry.append(dict(trace.summarize(case.index), plan_sha256=sha256(
                                plan.q.tobytes() + plan.qd.tobytes() + plan.qdd.tobytes()
                                + ",".join(plan.labels).encode() + f"/{plan.attach_index}/{plan.release_index}".encode()).hexdigest()))
        poses.append(pose)
        if run_motion:
            trials.append(row)
    if run_motion:
        for case, fault in zip(trial_cases(seed + 2, len(FAULTS)), FAULTS):
            mujoco.mj_resetData(scene.model, scene.data)
            scene.configure(park, case.truth)
            try:
                detected = observe(camera, rng, estimate, fault=fault)
                requested = synthesize(detected, params).reference(0)
            except ValueError as error:
                outcome = safe_hold(scene, params, str(error), revision=revision, torque_log=telemetry is not None)
            else:
                outcome = safe_hold(scene, params, "fault was not rejected", requested,
                                    revision=revision, torque_log=telemetry is not None)
            stress.append(dict(provenance=PROVENANCE, trial=case.index, fault=fault, **outcome))
    return poses, trials, stress


def metrics(poses, trials, stress):
    position = [row["position_mm"] for row in poses if row["status"] == "ok"]
    tracking = [row["peak_tracking_mrad"] for row in trials if row["accepted"]]
    return dict(detected=len(position), trials=len(trials), position_rmse_mm=float(np.sqrt(np.mean(np.square(position)))) if position else None,
                position_max_mm=max(position, default=None), yaw_max_deg=max((row["yaw_error_deg"] for row in poses
                                                                           if row["status"] == "ok"), default=None),
                accepted=len(tracking), placed=sum(row["success"] for row in trials),
                tracking_max_mrad=max(tracking, default=None), limits=sum(row["joint_limit_violations"] for row in trials),
                holds=sum(row["mode"] == "HOLD" for row in stress), faults=len(stress),
                unsafe=sum(row["unsafe_commands"] for row in stress))


def write_csv(path, rows):
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, rows[0].keys(), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def _plot(path, title, xlabel, ylabel, points, xlim, ylim, guides=()):
    def xy(x, y):
        return 74 + 548 * (x - xlim[0]) / (xlim[1] - xlim[0]), 337 - 275 * (y - ylim[0]) / (ylim[1] - ylim[0])

    lines = ['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 660 412" role="img">',
             f'<title>{escape(title)}</title><rect width="660" height="412" fill="#fafbfd"/>',
             '<g font-family="sans-serif" fill="#172836">',
             f'<text x="74" y="34" font-size="19" font-weight="bold">{escape(title)}</text>',
             f'<text x="348" y="389" text-anchor="middle" font-size="13">{escape(xlabel)}</text>',
             f'<text x="17" y="196" text-anchor="middle" transform="rotate(-90 17 196)" font-size="13">{escape(ylabel)}</text>']
    for xx, yy in zip(np.linspace(*xlim, 6), np.linspace(*ylim, 6)):
        col, row = xy(xx, yy)
        lines.extend([f'<path d="M {col:.2f} 62 V 337 M 74 {row:.2f} H 622" stroke="#dde4ea" fill="none"/>',
                      f'<text x="{col:.2f}" y="356" text-anchor="middle" font-size="11">{xx:.3g}</text>',
                      f'<text x="66" y="{row + 4:.2f}" text-anchor="end" font-size="11">{yy:.3g}</text>'])
    for start, end in guides:
        first, second = xy(*start), xy(*end)
        lines.append(f'<path d="M {first[0]:.2f} {first[1]:.2f} L {second[0]:.2f} {second[1]:.2f}" stroke="#677b87" stroke-dasharray="5 4"/>')
    for xx, yy, color, label in points:
        col, row = xy(xx, yy)
        lines.append(f'<circle cx="{col:.2f}" cy="{row:.2f}" r="5" fill="{color}" stroke="white"><title>{escape(label)}</title></circle>')
    lines.append('</g></svg>\n')
    path.write_text("\n".join(lines), encoding="utf-8")


def write_plots(output, calibration, poses, trials):
    good, secondary, bad = "#007d71", "#405ea8", "#c0363a"
    noisy = calibration["noisy"]
    points = [(index, error, color, f"{label} pose {index}: {error:.3f} px {PROVENANCE}")
              for label, color, series in (("Fit", good, noisy["per_pose_rmse_px"]),
                                           ("Leave one out", secondary, noisy["loo_per_pose_rmse_px"]))
              for index, error in enumerate(series, 1)]
    _plot(output / "calibration_error.svg", "Calibration: fit (teal), leave one out (blue)", "Pose index [COMPUTED]",
          "Reprojection RMSE (px) [COMPUTED]", points, (0, len(noisy["per_pose_rmse_px"]) + 1), (0, 1.2))
    valid = [row for row in poses if row["status"] == "ok"]
    _plot(output / "pose_error.svg", "Cube center error by randomized trial", "Trial index [COMPUTED]",
          "Euclidean 3D error (mm) [COMPUTED]",
          [(row["trial"], row["position_mm"], good, f'Yaw error {row["yaw_error_deg"]:.3f} deg {PROVENANCE}') for row in valid],
          (0, len(poses) + 1), (0, max([5.5] + [row["position_mm"] + .2 for row in valid])),
          [((0, 5.), (len(poses) + 1, 5.))])
    _plot(output / "workspace.svg", "Pick locations: placed (teal), failed (red); target (blue)",
          "Base X (m) [COMPUTED]", "Base Y (m) [COMPUTED]",
          [(row["x_m"], row["y_m"], good if row["success"] else bad, f'Trial {row["trial"]} {PROVENANCE}') for row in trials]
          + [(PLACE[0], PLACE[1], secondary, "Fixed target [ASSUMED]")], (.04, .32), (-.29, .29))
    upper = max([5.5] + [row["position_mm"] for row in valid])
    count, edges = np.histogram([row["position_mm"] for row in valid], bins=np.arange(0, upper + .5, .5))
    _plot(output / "pose_histogram.svg", "Cube center error: counts by half-mm bin", "Bin midpoint (mm) [COMPUTED]",
          "Count [COMPUTED]", [(float((lo + hi) / 2), int(total), good, f"{lo:g} to {hi:g} mm: {total} {PROVENANCE}")
                                for lo, hi, total in zip(edges, edges[1:], count)], (0, edges[-1]), (0, max(1, int(count.max())) + 1))
    for name, key, label, gate in (("tracking", "peak_tracking_mrad", "Worst joint error (mrad)", 5.),
                                    ("placement", "placement_mm", "Placement distance (mm)", 10.)):
        points = [(row["trial"], row[key], good if row[key] <= gate else bad, f'{row[key]:.4f} {PROVENANCE}')
                  for row in trials if row[key] is not None]
        end = len(trials) + 1
        _plot(output / f"{name}.svg", f"{label} by trial; dashed line = ticket limit", "Trial index [COMPUTED]",
              label + " [COMPUTED]", points, (0, end), (0, 1.12 * max([gate] + [point[1] for point in points])),
              [((0, gate), (end, gate))])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("calibration", "detector", "benchmark"))
    parser.add_argument("--backend", choices=("auto", "egl", "numpy"), default="auto")
    parser.add_argument("--output", type=Path, default=ROOT / "results")
    parser.add_argument("--extrinsic-audit", action="store_true")
    parser.add_argument("--controller", choices=("baseline", "revised"), default="baseline")
    parser.add_argument("--telemetry", action="store_true")
    args = parser.parse_args()
    output = args.output.resolve()
    if (not output.is_relative_to(ROOT) or output.is_relative_to(ROOT / "ref")
            or any(part.startswith(".") for part in output.relative_to(ROOT).parts)):
        parser.error("output must be inside this project and outside staged inputs")
    if args.extrinsic_audit and (args.mode != "detector" or output == ROOT / "results"):
        parser.error("the extrinsic audit requires detector mode and a separate output directory")
    output.mkdir(parents=True, exist_ok=True)
    calibration = calibrated()
    (output / "calibration.json").write_text(json.dumps(calibration, indent=2) + "\n", encoding="utf-8")
    if args.mode == "calibration":
        print(f'CALIBRATION {PROVENANCE}: noisy translation={calibration["noisy"]["translation_mm"]:.3f} mm, '
              f'rotation={calibration["noisy"]["rotation_deg"]:.3f} deg, '
              f'reprojection={calibration["noisy"]["reprojection_rmse_px"]:.3f} px')
        return
    revised = args.controller == "revised"
    telemetry = [] if args.telemetry or revised else None
    with Camera(Scene(), args.backend) as camera:
        poses, trials, stress = benchmark(camera, np.asarray(calibration["noisy"]["T_base_cam"]),
                                          run_motion=args.mode == "benchmark", audit=args.extrinsic_audit,
                                          revised=revised, telemetry=telemetry)
        backend, fallback = camera.backend, camera.fallback_reason
    write_csv(output / "pose_errors.csv", poses)
    stats = metrics(poses, trials, stress)
    if trials:
        write_csv(output / "grasp_trials.csv", trials)
        write_csv(output / "occlusion_stress.csv", [{key: value for key, value in row.items() if key != "torque"}
                                                     for row in stress])
        write_plots(output, calibration, poses, trials)
        if not revised:
            audit = tracking_audit()
            (output / "tracking_audit.json").write_text(json.dumps(audit, indent=2) + "\n", encoding="utf-8")
            print(f'STATIONARY TRACKING {PROVENANCE}: terminal max mrad by payload kg: '
                  + ", ".join(f'{case["payload_kg"]:.2f}={case["peak_terminal_tracking_mrad"]:.3f}' for case in audit["cases"]))
        if telemetry is not None:
            record = dict(provenance=PROVENANCE, requested_backend=args.backend, backend=backend, fallback_reason=fallback,
                          controller=control_rev.CONTROLLER_ID if revised else "upstream_pd_ct_fixed_payload",
                          actuator_limits=params_limits_dict(), metrics=stats, trials=trials, telemetry=telemetry, faults=stress)
            (output / "trial_audit.json").write_text(json.dumps(record, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(f'{args.mode.upper()} {PROVENANCE}: backend={backend}, cv2={find_spec("cv2") is not None}, '
          + json.dumps(stats, sort_keys=True))


def params_limits_dict():
    limits = controller().limits
    return {key: dict(zip(JOINT_NAMES, getattr(limits, key))) for key in ("position", "velocity", "acceleration", "torque")}


if __name__ == "__main__":
    main()
