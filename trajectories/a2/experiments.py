"""Reproduce CSV logs, hand-written SVGs, provenance, gates and report.

New experiment inputs [ASSUMED]; imported A1 inputs [FROM FILE]; all measured
CSV columns are tagged [COMPUTED] in their headers. Plot coordinates/layout
constants are presentation choices [ASSUMED], ticks are [COMPUTED].
Run sequentially with BLAS thread counts set to one.
"""
import argparse
import csv
import hashlib
from html import escape
import json
from pathlib import Path
import platform
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import scipy

from arm4.kin import fk, ik
from arm4.model import LIMITS, load_model
from arm4.sizing import inverse
from .control import Mode, Reference, State, parameters, safety_transition, step
from .limits import ROOT
from .sim import COULOMB, FRICTION_WIDTH, VISCOUS, Plant, simulate
from .trajectory import DT, make_cycle, make_line

OUT = ROOT / "results"
COLORS = ("#0284c7", "#d97706", "#8b5cf6", "#059669")
JOINTS = ("yaw", "shoulder", "elbow", "wrist")


def write_csv(path, rows):
    with path.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def trajectory_csv(name, trajectory, dynamics):
    rows = []
    for i, t in enumerate(trajectory.time):
        torque = dynamics.inverse(trajectory.q[i], trajectory.qd[i], trajectory.qdd[i])
        row = {"time_s [COMPUTED]": t, "segment": trajectory.labels[i]}
        for key, values, unit in (
                ("q", trajectory.q[i], "rad"), ("qd", trajectory.qd[i], "rad_s"),
                ("qdd", trajectory.qdd[i], "rad_s2"), ("feedforward", torque, "Nm")):
            row.update({f"{key}_{joint}_{unit} [COMPUTED]": value
                        for joint, value in zip(JOINTS, values)})
        for key, value in zip(("x_m", "y_m", "z_m", "phi_rad"), trajectory.pose[i]):
            row[f"reference_{key} [COMPUTED]"] = value
        rows.append(row)
    write_csv(OUT / f"reference_{name}.csv", rows)


def records_csv(name, records):
    rows = []
    for r in records:
        row = {"time_s [COMPUTED]": r["time"], "segment": r["segment"], "fsm": r["mode"],
               "error_norm_m [COMPUTED]": r["error_norm"],
               "saturated [COMPUTED]": int(r["saturated"])}
        for key, unit in (("q", "rad"), ("qd", "rad_s"), ("torque", "Nm"), ("raw", "Nm")):
            row.update({f"{key}_{joint}_{unit} [COMPUTED]": value
                        for joint, value in zip(JOINTS, r[key])})
        for key in ("actual", "target", "error"):
            row.update({f"{key}_{axis}_m [COMPUTED]": value
                        for axis, value in zip("xyz", r[key])})
        rows.append(row)
    write_csv(OUT / f"{name}.csv", rows)


def svg_panels(path, title, panels):
    """SVG time-series; each panel = title, unit, curves, optional bounds."""
    width, panel_height, left, right = 1080, 280, 100, 800  # layout [ASSUMED]
    height = 70 + panel_height * len(panels)
    svg = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">',
           '<rect width="100%" height="100%" fill="white"/>',
           '<g font-family="sans-serif" font-size="12" fill="#0f172a">',
           f'<text x="30" y="28" font-size="20">{escape(title)}</text>',
           '<text x="30" y="50">Simulation only · all numeric data and ticks [COMPUTED]</text>']
    for p, panel in enumerate(panels):
        title_text, unit, curves, bounds = panel
        top, bottom = 95 + p * panel_height, 270 + p * panel_height
        max_t = max(float(c[1][-1]) for c in curves)
        all_y = np.concatenate([np.asarray(c[2]) for c in curves] + [np.asarray(bounds or [0.])])
        low, high = min(0., float(all_y.min())), max(0., float(all_y.max()))
        padding = max((high-low) * .08, 1e-6)
        if low < 0:
            low -= padding
        high += padding
        def point(t, y):
            return (left + (right-left) * float(t)/max_t,
                    bottom - (bottom-top) * (float(y)-low)/(high-low))
        svg.append(f'<text x="{left}" y="{top-17}" font-size="15">{escape(title_text)} · {escape(unit)}</text>')
        for tick in range(5):
            value = low + (high-low)*tick/4
            y = point(0, value)[1]
            svg += [f'<path d="M{left} {y:.2f} H{right}" stroke="#e2e8f0"/>',
                    f'<text x="{left-8}" y="{y+4:.2f}" text-anchor="end">{value:.3g}</text>']
        for tick in range(6):
            value = max_t*tick/5
            x = point(value, 0)[0]
            svg.append(f'<text x="{x:.2f}" y="{bottom+20}" text-anchor="middle">{value:.2f}</text>')
        svg.append(f'<text x="{(left+right)/2}" y="{bottom+39}" text-anchor="middle">Time (s) [COMPUTED]</text>')
        for bound in bounds:
            y = point(0, bound)[1]
            svg.append(f'<path d="M{left} {y:.2f} H{right}" stroke="#64748b" stroke-dasharray="5 4"/>')
        for k, (label, times, values) in enumerate(curves):
            # Draw a display decimation; complete unsmoothed data remain in CSV.
            indices = np.unique(np.r_[np.arange(0, len(times), max(1, len(times)//900)), len(times)-1])
            points = " ".join(f"{point(times[i], values[i])[0]:.2f},{point(times[i], values[i])[1]:.2f}" for i in indices)
            color = COLORS[k % len(COLORS)]
            svg += [f'<polyline fill="none" stroke="{color}" stroke-width="1.6" points="{points}"/>',
                    f'<path d="M825 {top+20*k} h24" stroke="{color}" stroke-width="3"/>',
                    f'<text x="855" y="{top+20*k+4}">{escape(label)}</text>']
        if bounds:
            svg.append(f'<text x="825" y="{top+110}" fill="#475569">dashed: torque bounds</text>')
    svg.append('</g></svg>')
    path.write_text("\n".join(svg) + "\n")


def input_manifest():
    """Hash original inputs and local copies without touching A1."""
    source = ROOT.parent / "codexk_arm_a1"
    mapping = {f"arm4/{name}": f"arm4/{name}" for name in (
        "kin.py", "model.py", "sizing.py", "arm4.xml", "mass_properties.json", "__init__.py")}
    mapping["ACTUATOR_TRADE.md"] = "inputs/a1/ACTUATOR_TRADE.md"
    for name in ("torque_summary.csv", "dynamic_moves.csv", "moves.csv"):
        mapping[f"arm4/results/{name}"] = f"inputs/a1/results/{name}"
    for name in ("test_kin.py", "test_model.py", "test_sizing.py"):
        mapping[f"tests/{name}"] = f"tests/{name}"
    rows = []
    for original, local in mapping.items():
        original_hash = hashlib.sha256((source / original).read_bytes()).hexdigest()
        local_hash = hashlib.sha256((ROOT / local).read_bytes()).hexdigest()
        if original_hash != local_hash:
            raise RuntimeError(f"A1 snapshot differs: {local}")
        rows.append({"source [FROM FILE]": original, "local": local,
                     "sha256 [COMPUTED]": local_hash, "byte_identical [COMPUTED]": True})
    return rows


def independent_validation():
    rng = np.random.default_rng(1126)  # verification seed [ASSUMED]
    inverse_error, fk_ik_error, site_error = 0., 0., 0.
    for payload in (0., .5, 1.):  # validation payloads [ASSUMED]
        model, dynamics = load_model(payload), parameters(payload_kg=payload).dynamics
        data = mujoco.MjData(model)
        for _ in range(300):  # sample count [ASSUMED]
            q = rng.uniform(LIMITS[:, 0], LIMITS[:, 1])
            qd, qdd = rng.uniform(-12, 12, (2, 4))  # rad/s, rad/s² [ASSUMED]
            inverse_error = max(inverse_error, float(np.max(np.abs(
                dynamics.inverse(q, qd, qdd) - inverse(model, data, q, qd, qdd)))))
            site_error = max(site_error, float(np.max(np.abs(
                fk(q)[:3] - data.site_xpos[model.site("tool").id]))))
            for candidate in ik(fk(q)):
                fk_ik_error = max(fk_ik_error, float(np.max(np.abs(fk(candidate) - fk(q)))))
    return {"max_inverse_torque_difference_Nm [COMPUTED]": inverse_error,
            "max_fk_ik_pose_difference_m_or_rad [COMPUTED]": fk_ik_error,
            "max_fk_site_difference_m [COMPUTED]": site_error,
            "states [COMPUTED]": 900}


def safety_evidence():
    params = parameters()
    good = State((0., .5, -.8, .3), (0.,)*4, Mode.RUN)  # demo state [ASSUMED]
    ref = Reference(good.q, good.qd, good.qd)
    rows = []
    for kind in ("joint", "velocity"):
        q, qd = np.array(good.q), np.array(good.qd)
        if kind == "joint":
            q[0] = params.limits.position[0][1] + .001  # injected excess rad [ASSUMED]
        else:
            qd[0] = params.limits.velocity[0] + .001  # rad/s excess [ASSUMED]
        bad = State(tuple(q), tuple(qd), Mode.RUN)
        mode = safety_transition(Mode.RUN, bad, params.limits)
        torque = step(bad, ref, params)
        rows.append({"injection": kind, "before": "RUN", "after": mode.value,
                     "yaw_q_rad [ASSUMED]": q[0], "yaw_qd_rad_s [ASSUMED]": qd[0],
                     "max_abs_torque_Nm [COMPUTED]": float(np.max(np.abs(torque))),
                     "restart_without_reset": safety_transition(mode, good, params.limits, "start").value})
    write_csv(OUT / "safety_stop.csv", rows)
    return all(r["after"] == "FAULT" and r["max_abs_torque_Nm [COMPUTED]"] == 0.
               and r["restart_without_reset"] == "FAULT" for r in rows)


def run():
    OUT.mkdir(exist_ok=True)
    manifest = input_manifest()
    params = parameters()
    trajectories = {name: factory(params.dynamics, params.limits)
                    for name, factory in (("line", make_line), ("cycle", make_cycle))}
    summaries, logs = [], {}
    # Fixed test matrix [ASSUMED]; endpoints correspond to requested mass error.
    plants = {"nominal": Plant(), "friction": Plant(1., True),
              "minus20": Plant(.8, True), "plus20": Plant(1.2, True)}
    for name, trajectory in trajectories.items():
        trajectory_csv(name, trajectory, params.dynamics)
        for controller in ("ct", "pd"):
            for plant_name, plant in plants.items():
                trial = f"{name}_{controller}_{plant_name}"
                summary, records = simulate(trajectory, controller, plant)
                summary.update(task=name, plant=plant_name, trial=trial)
                summaries.append(summary)
                logs[trial] = records
                records_csv(trial, records)
                print(f'{trial}: RMS {summary["rms_error_mm"]:.6f} mm [COMPUTED], '
                      f'saturated {summary["saturation_samples"]} [COMPUTED], '
                      f'complete={summary["completed"]}', flush=True)
        panels = []
        for controller in ("ct", "pd"):
            curves = []
            for plant_name in plants:
                records = logs[f"{name}_{controller}_{plant_name}"]
                curves.append((plant_name, np.array([r["time"] for r in records]),
                               np.array([r["error_norm"] for r in records])*1000))
            panels.append((f"{controller.upper()} tracking error norm", "mm [COMPUTED]", curves, []))
        svg_panels(OUT / f"tracking_{name}.svg", f"{name.capitalize()} tool tracking", panels)
    panels = []
    for j, joint in enumerate(JOINTS):
        curves = []
        for controller in ("ct", "pd"):
            records = logs[f"cycle_{controller}_nominal"]
            curves.append((controller.upper(), np.array([r["time"] for r in records]),
                           np.array([r["torque"][j] for r in records])))
        limit = params.limits.torque[j]
        panels.append((joint, "N m [COMPUTED]", curves, [-limit, limit]))
    svg_panels(OUT / "torque_cycle.svg", "Nominal payload cycle · joint torque", panels)
    detail = [(title, unit, curves, []) for title, unit, curves, bounds in panels]
    svg_panels(OUT / "torque_cycle_detail.svg", "Nominal payload cycle · torque detail", detail)
    config_keys = {"mass_scale", "payload_kg", "friction"}
    scalars = [{f'{key} [{"ASSUMED" if key in config_keys else "COMPUTED"}]'
                if isinstance(value, (int, float)) else key: value
                for key, value in row.items() if not isinstance(value, list)} for row in summaries]
    write_csv(OUT / "summary.csv", scalars)
    validation = independent_validation()
    safety_pass = safety_evidence()
    gates = {
        "nominal_line_CT_rms": all(r["rms_error_mm"] <= 2. for r in summaries
                                  if r["task"] == "line" and r["controller"] == "ct" and r["plant"] == "nominal"),
        "mismatch_line_CT_rms": all(r["rms_error_mm"] <= 5. for r in summaries
                                   if r["task"] == "line" and r["controller"] == "ct" and r["plant"] in ("minus20", "plus20")),
        "nominal_cycle_no_saturation": all(r["saturation_samples"] == 0 for r in summaries
                                          if r["task"] == "cycle" and r["plant"] == "nominal"),
        "all_trials_complete_without_fault_or_warning": all(
            r["completed"] and r["final_mode"] == "RUN" and r["warning_count"] == 0 for r in summaries),
        "reference_limits": all(max(t.certification.values()) <= .80 for t in trajectories.values()),
        "safety_stop": safety_pass,
        "inverse_dynamics": validation["max_inverse_torque_difference_Nm [COMPUTED]"] <= 1e-10,
    }
    metadata = {
        "numeric_provenance": "All trial summaries and certification numbers COMPUTED; plant configuration ASSUMED; copied inputs FROM FILE.",
        "python [FROM FILE]": platform.python_version(), "numpy [FROM FILE]": np.__version__,
        "scipy [FROM FILE]": scipy.__version__, "mujoco [FROM FILE]": mujoco.__version__,
        "control_dt_s [ASSUMED]": DT, "payload_kg [ASSUMED]": .5,
        "gains [ASSUMED]": {c: {"kp": parameters(c).kp, "kd": parameters(c).kd} for c in ("ct", "pd")},
        "limits [FROM FILE, acceleration policy ASSUMED]": {
            "velocity_rad_s": params.limits.velocity, "acceleration_rad_s2": params.limits.acceleration,
            "torque_Nm": params.limits.torque, "position_rad": params.limits.position},
        "friction [ASSUMED]": {"viscous_Nms_rad": VISCOUS.tolist(), "coulomb_Nm": COULOMB.tolist(),
                               "regularization_rad_s": FRICTION_WIDTH},
        "inputs": manifest, "validation": validation, "gates [COMPUTED]": gates,
        "trajectories [COMPUTED]": {
            name: {"duration_s": t.time[-1], "samples": len(t.time), "certification": t.certification,
                   "segments": [{"name": s.name, "kind": s.kind, "duration_s": s.duration,
                                 "start": s.start, "end": s.end} for s in t.segments]}
            for name, t in trajectories.items()},
        "trials [COMPUTED]": summaries}
    (OUT / "evidence.json").write_text(json.dumps(metadata, indent=2) + "\n")
    report(metadata)


def report(metadata):
    junit_path = OUT / "pytest.xml"
    test_results = {"tests": 0, "failures": 0, "errors": 0, "skipped": 0}
    if junit_path.exists():
        xml = ET.parse(junit_path).getroot()
        for suite in xml.iter("testsuite"):
            for key in test_results:
                test_results[key] += int(suite.get(key, 0))
    tests_pass = test_results["tests"] > 0 and not any(
        test_results[k] for k in ("failures", "errors", "skipped"))
    gates = dict(metadata["gates [COMPUTED]"], pytest=tests_pass)
    trials = metadata["trials [COMPUTED]"]
    nominal_line = next(r for r in trials if r["trial"] == "line_ct_nominal")
    worst_line = max(r["rms_error_mm"] for r in trials if r["task"] == "line"
                     and r["controller"] == "ct" and r["plant"] in ("minus20", "plus20"))
    lines = [
        "# ARM_A2_REPORT — simulation only", "",
        f'Computed-torque Cartesian-line RMS error is **{nominal_line["rms_error_mm"]:.6f} mm [COMPUTED]** nominal '
        f'and at most **{worst_line:.6f} mm [COMPUTED]** at the tested mass/inertia error endpoints with friction. '
        f'**{test_results["tests"]} tests [COMPUTED] passed** in the recorded pytest run. '
        f'All declared gates {"PASS" if all(gates.values()) else "do not pass"}.', "",
        "This is a numerical control study with provisional ideal torque channels. "
        "It does not validate an actuator purchase, collision avoidance, grasping, or hardware safety.", "",
        "## Reproduce and inspect", "",
        "Run from this folder; simulations and pytest execute sequentially. No installs, downloads, git, "
        "external services, or display are needed. BLAS thread limits prevent extra numerical worker processes.", "",
        "```bash",
        "source ~/venvs/wbs/bin/activate",
        "export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1",
        "python -m pytest -q --junitxml=results/pytest.xml > results/pytest.txt 2>&1",
        "python -m a2.experiments",
        "```", "",
        "The shell numeric literals above are configuration/redirection syntax [ASSUMED]. "
        "Tests exercise the controllers directly; they do not rely on saved experiment results.", "",
        "Evidence: [pytest output](results/pytest.txt), [JUnit](results/pytest.xml), "
        "[summary CSV](results/summary.csv), [all configuration and input hashes](results/evidence.json), "
        "[reference line](results/reference_line.csv), [reference cycle](results/reference_cycle.csv). "
        "Per-trial CSV filenames match the table's trial identifiers. Numeric CSV columns carry provenance tags; "
        "numbers within metadata inherit the tag on their containing key. "
        "All numeric contents in the byte-identical inherited sources and actuator files are [FROM FILE]; "
        "their original model assumptions remain assumptions.", "",
        "## Actuator limits and assumptions", "",
        "Inputs were copied locally, never imported from the sibling directory. The hash manifest confirms "
        "byte equality to ARM_A1 at experiment time. "
        "The [actuator trade](inputs/a1/ACTUATOR_TRADE.md) has provisional recommendations, "
        "not a complete confirmed hardware choice. The yaw and shoulder stronger-channel peak targets "
        "serve as ideal saturation caps. Elbow and wrist caps use the candidate's geared peak output. "
        "Continuous torque, bus power, thermal duty and a coupled torque-speed curve are not specified by these caps.", "",
        "| Joint | Peak cap, N m | Velocity cap, rad/s | Planning acceleration, rad/s² |",
        "|---|---:|---:|---:|",
    ]
    lim = metadata["limits [FROM FILE, acceleration policy ASSUMED]"]
    for j, name in enumerate(JOINTS):
        # Actuator peak conversion for candidate elbow/wrist is computed from file.
        tag = "[FROM FILE]" if j < 2 else "[COMPUTED]"
        lines.append(f'| {name} | {lim["torque_Nm"][j]:.6f} {tag} | '
                     f'{lim["velocity_rad_s"][j]:.6f} [FROM FILE] | '
                     f'{lim["acceleration_rad_s2"][j]:.6f} [COMPUTED] |')
    lines += [
        "", "Elbow/wrist peak caps use motor peak **1.67 N m [FROM FILE]**, ratios "
        "**10 [FROM FILE] / 8 [FROM FILE]** and efficiency **0.80 [FROM FILE]**. "
        "Yaw/shoulder caps are the **1 kg [FROM FILE]** design targets from the copied torque summary. "
        "Velocity caps retain the conservative A1 move-set requirements, within the provisional speed screens. "
        "A1 supplies no actuator acceleration rating: the planning policy [ASSUMED] takes each joint's "
        "largest sized-move quintic acceleration, recomputed from the copied moves. It is a workload ceiling, "
        "not a motor acceleration specification.", "",
        "Reference generation uses at most **80% [ASSUMED]** of the speed, acceleration and predicted-torque caps. "
        "Segments are stretched by a factor **1.25 [ASSUMED]** until feasible, then checked at "
        "**0.5 ms [ASSUMED]** spacing, including every command tick. "
        "Static torque infeasibility, out-of-range poses, IK branch jumps and near singularities raise errors. "
        "Dense certification with headroom is empirical; it is not a proof between samples.", "",
        "The inherited geometry, inertias and diagonal rotor model are unchanged. "
        "MuJoCo uses its inherited RK integrator and disabled contacts/constraints. "
        "The controller runs at **1 kHz [ASSUMED, requested]** with torque held between updates. "
        "This is a simulation time rate, not a measured firmware execution-time guarantee.", "",
        "## Trajectory and controller definitions", "",
        "Joint segments use rest-to-rest quintic progress. Cartesian segments apply the same progress "
        "to a tool-pose line, solve analytic IK on the nearby branch, and compute velocity and acceleration "
        "from the pose Jacobian and its analytic time derivative. The Cartesian path is exact at evaluation "
        "points; no joint-space interpolation approximation defines the line. Tool pitch is the inherited "
        "unwrapped yaw-plane scalar.", "",
        "The line runs from **(0.30, −0.10, 0.18) m [ASSUMED]** to "
        "**(0.23, 0.13, 0.25) m [ASSUMED]**, with pitch **0 rad [ASSUMED]**. "
        "Each experiment starts at the exact first reference with zero velocity [ASSUMED].", "",
        "The cycle is home → above object → down → pickup dwell → lift → place → place dwell → home. "
        "Home joints are **(−30, 65, −100, 35) degrees [ASSUMED]**; above/down/lift positions are "
        "**(0.27, −0.09, 0.22/0.13/0.26) m [ASSUMED]** and place is "
        "**(0.23, 0.16, 0.16) m [ASSUMED]**. Pitch is **0 rad [ASSUMED]**. "
        "A **0.5 kg [ASSUMED, requested]** point payload is attached throughout, including the outbound "
        "and return legs. Pickup/place are waypoint semantics; there is no simulated attachment, release, "
        "gripper actuator, contact or grasp-retention test.", "",
        "| Segment | Space | Duration, s |",
        "|---|---|---:|",
    ]
    for s in metadata["trajectories [COMPUTED]"]["cycle"]["segments"]:
        lines.append(f'| {s["name"]} | {s["kind"]} | {s["duration_s"]:.3f} [COMPUTED] |')
    for name, data in metadata["trajectories [COMPUTED]"].items():
        cert = data["certification"]
        lines.append(f'\n{name.capitalize()} duration **{data["duration_s"]:.3f} s [COMPUTED]**, '
                     f'**{data["samples"]} samples [COMPUTED]**; largest reference fractions '
                     f'velocity **{cert["velocity"]:.6f} [COMPUTED]**, '
                     f'acceleration **{cert["acceleration"]:.6f} [COMPUTED]**, '
                     f'torque **{cert["torque"]:.6f} [COMPUTED]**.')
    lines += [
        "", "`step(state, ref, params) -> torque` and `safety_transition(...) -> mode` are pure functions. "
        "All state and parameters are explicit; the simulation harness stores the returned FSM mode. "
        "Nominal inverse dynamics derives its rigid-body parameters from the copied `model.py` and "
        "independently calculates the mass matrix, Coriolis/centrifugal bias and gravity. "
        "It does not call MuJoCo inverse dynamics inside control.", "",
        "PD+gravity: `tau = g(q) + Kp*(qr-q) + Kd*(qdr-qd)`. "
        "Computed torque: `tau = M(q)*(qddr + Kp*(qr-q) + Kd*(qdr-qd)) + C(q,qd)*qd + g(q)`. "
        "Both commands pass through the same safety guards and per-joint torque clamp.", "",
        "Computed-torque gains are **Kp=(2500, 2500, 2500, 2500) s⁻² [ASSUMED]**, "
        "**Kd=(100, 100, 100, 100) s⁻¹ [ASSUMED]**. "
        "Independent PD gains are **Kp=(100, 180, 90, 25) N m/rad [ASSUMED]**, "
        "**Kd=(8, 12, 5, 1.2) N m s/rad [ASSUMED]**. "
        "Gains and references are frozen across all plants; PD has no inertia or acceleration feedforward.", "",
        "## Mismatch and friction", "",
        "The controller always uses the nominal model. Perturbed plants uniformly scale all structural "
        "body masses, principal inertias and joint armatures by **0.8 [ASSUMED]** or **1.2 [ASSUMED]**; "
        "the tool payload remains **0.5 kg [ASSUMED, requested]**. "
        "COMs and geometry stay fixed. These are the requested **±20% [ASSUMED]** structural model-error "
        "endpoints, not an exhaustive independent parameter uncertainty box.", "",
        "Friction plants add viscous coefficients **(0.015, 0.025, 0.010, 0.004) N m s/rad [ASSUMED]** "
        "and smoothed Coulomb coefficients **(0.040, 0.060, 0.025, 0.010) N m [ASSUMED]**. "
        "Coulomb torque is `-Fc*tanh(qd/v0)` with **v0=0.01 rad/s [ASSUMED]**, "
        "sampled at the control tick; MuJoCo applies viscous damping during integration. "
        "This deliberately avoids `frictionloss`, which would be ineffective with inherited constraints disabled. "
        "The friction-only plant isolates this contribution. Nominal plants have no added friction.", "",
        "## Results", "",
        "RMS is the square root of the mean squared Euclidean tool-position error over every "
        "control sample, including endpoints and declared dwells. Errors use MuJoCo's tool site and the "
        "time-matched Cartesian reference. No transient samples are discarded. "
        "Torque fraction is the largest absolute applied torque divided by its joint's cap. "
        "Peak is the largest instantaneous tool-position error.", "",
        "| Trial / CSV | RMS, mm | Peak, mm | Final, mm | Saturation samples | Peak torque fraction |",
        "|---|---:|---:|---:|---:|---:|",
    ]
    for r in trials:
        lines.append(f'| [{r["trial"]}](results/{r["trial"]}.csv) | {r["rms_error_mm"]:.6f} [COMPUTED] | '
                     f'{r["max_error_mm"]:.6f} [COMPUTED] | {r["endpoint_error_mm"]:.6f} [COMPUTED] | '
                     f'{r["saturation_samples"]} [COMPUTED] | {r["max_torque_fraction"]:.6f} [COMPUTED] |')
    lines += [
        "", "![Line tracking error](results/tracking_line.svg)", "",
        "![Cycle tracking error](results/tracking_cycle.svg)", "",
        "![Nominal cycle torque and caps](results/torque_cycle.svg)", "",
        "![Nominal cycle torque detail](results/torque_cycle_detail.svg)", "",
        "## Safety and gates", "",
        "Assumed WBR-style adaptation: IDLE inhibits torque; an explicit arm event enters ARMED, and "
        "a separate start event enters RUN. Invalid/nonfinite measurements, joint-position or velocity "
        "violations, and invalid references force FAULT. A same-sample guard in `step` outputs zero torque. "
        "FAULT latches across start/arm requests and requires an explicit reset with valid measurements and "
        "speed at most **0.01 rad/s [ASSUMED]**, returning to IDLE. "
        "Disarm returns ARMED/RUN to IDLE. Torque saturation clamps without changing the FSM.", "",
        "The provided ARM_A1 files contain no WBR safety implementation; transition semantics are "
        "explicit assumptions, not verified source parity. This is a sampled torque-disable stop. "
        "There is no mechanical brake or post-fault gravity hold, and an unpowered arm may fall. "
        "No physical stop-distance claim is made. Fault injection evidence is in [safety_stop.csv](results/safety_stop.csv).", "",
        "| Gate | Outcome |",
        "|---|---|",
    ]
    gate_names = {
        "nominal_line_CT_rms": "Nominal CT Cartesian line RMS ≤ 2 mm [ASSUMED, requested]",
        "mismatch_line_CT_rms": "Both mass-error endpoints plus friction: CT line RMS ≤ 5 mm [ASSUMED, requested]",
        "nominal_cycle_no_saturation": "No saturation on nominal payload cycle, both controllers",
        "all_trials_complete_without_fault_or_warning": "Every trial completes without a fault or MuJoCo warning",
        "reference_limits": "Position, velocity, acceleration and predicted-torque reference limits",
        "safety_stop": "Position and velocity fault injection: torque disabled and fault latched",
        "inverse_dynamics": "Independent inverse dynamics matches MuJoCo",
        "pytest": "All collected tests pass",
    }
    for key, passed in gates.items():
        lines.append(f'| {gate_names[key]} | {"PASS" if passed else "FAIL"} [COMPUTED] |')
    lines += ["", "Independent seeded validation:"]
    for key, value in metadata["validation"].items():
        lines.append(f'- {key.split(" [")[0]}: **{value:.12g} [COMPUTED]**.')
    lines += [
        "", f'Pytest evidence: **{test_results["tests"]} tests [COMPUTED]**, '
        f'**{test_results["failures"]} failures [COMPUTED]**, **{test_results["errors"]} errors [COMPUTED]**, '
        f'**{test_results["skipped"]} skips [COMPUTED]**. '
        "The suite includes inherited kinematic/model/sizing tests plus independent inverse dynamics, "
        "Jacobian derivative, pure-function saturation, FSM inhibition/latching/reset, exact Cartesian "
        "derivatives, trajectory feasibility, successful stretching of deliberately short requests, "
        "tracking gates and the payload cycle.", "",
        "No collision, electrical, thermal, compliance, backlash, sensor noise, delay, contact, disturbance, "
        "real-time deadline or hardware tests are implied. The reported robust tracking is limited to the "
        "declared paths, gains and uniformly scaled endpoint plants.", "",
        "TARMA2_OK" if all(gates.values()) else "TARMA2_BLOCKED: a declared gate failed; see evidence above.",
    ]
    (ROOT / "ARM_A2_REPORT.md").write_text("\n".join(lines) + "\n")
    (OUT / "gates.json").write_text(json.dumps({
        "gates [COMPUTED]": gates, "pytest [COMPUTED]": test_results,
        "all_pass [COMPUTED]": all(gates.values())}, indent=2) + "\n")
    print("TARMA2_OK" if all(gates.values()) else "TARMA2_BLOCKED: failed gates", flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--report-only", action="store_true")
    args = parser.parse_args()
    if args.report_only:
        report(json.loads((OUT / "evidence.json").read_text()))
    else:
        run()
