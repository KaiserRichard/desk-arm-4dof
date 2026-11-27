"""Evaluate primary-run receipts and publish the two distinct controller verdicts."""
import csv
import json

import numpy as np

from arm4.model import JOINT_NAMES
from .grasp_planner import controller, synthesize
from .scene import ROOT, transform
from .telemetry import by_joint

RESULTS = ROOT / "results"
LOGS = ROOT / "logs"
PHASE_TICKS = dict(pre_grasp=1251, grasp=650, grasp_dwell=50, lift=650, pre_place=1250,
                   place=650, place_dwell=50, retreat=650)
BACKENDS = ("egl", "numpy")
CONTROLLERS = ("baseline", "revised")


def load(path):
    return json.loads(path.read_text())


def receipt_pass(name):
    file = LOGS / f"{name}.exit"
    return file.is_file() and file.read_text().strip() == "0"


def summarize(record):
    trials = [row for row in record["trials"] if row["accepted"]]
    traces = record["telemetry"]
    faults = record["faults"]
    phases = {}
    for name in PHASE_TICKS:
        rows = [trace["phases"][name] for trace in traces if name in trace["phases"]]
        if not rows:
            continue
        applied = [row for row in rows if row["applied_samples"]]
        commanded = [row for row in rows if row["command_samples"]]
        phases[name] = {**{key: sum(row.get(key, 0) for row in rows)
                           for key in ("scored_samples", "command_samples", "applied_samples", "clipped_ticks")},
                        "max_mrad": maxima(rows, "max_mrad"),
                        "peak_raw_nm": maxima(commanded, "peak_raw_nm"),
                        "peak_command_nm": maxima(commanded, "peak_command_nm"),
                        "peak_applied_nm": maxima(applied, "peak_applied_nm"),
                        "max_command_applied_delta_nm": maxima(applied, "max_command_applied_delta_nm")}
    peak = max((dict(trace["peak"], trial=trace["trial"]) for trace in traces if "peak" in trace),
               key=lambda event: event["error_mrad"], default=None)
    coverage = (
        bool(trials) and [trace["trial"] for trace in traces] == [row["trial"] for row in trials]
        and all(trace["scored_samples"] == row["control_samples"] == sum(PHASE_TICKS.values())
                and {name: phase["scored_samples"] for name, phase in trace["phases"].items()} == PHASE_TICKS
                and all(phase["command_samples"] == PHASE_TICKS[name]
                        and phase["applied_samples"] == PHASE_TICKS[name] - int(name == "retreat")
                        for name, phase in trace["phases"].items())
                for trace, row in zip(traces, trials)))
    return dict(peak=peak, coverage_complete=coverage, phases=phases, stats=record["metrics"],
                placement_max_mm=max((row["placement_mm"] for row in trials if row["placement_mm"] is not None), default=None),
                planned_clearance_mm=minimum(trials, "planned_clearance_mm"),
                observed_clearance_mm=minimum(trials, "observed_clearance_mm"),
                planned_gap_mm=minimum(trials, "planned_finger_gap_mm"),
                observed_attach_gap_mm=minimum(trials, "observed_finger_gap_mm"),
                minimum_sigma=minimum(trials, "minimum_sigma"), transit_mm=minimum(trials, "transit_height_mm"),
                measured_margin=minimum(traces, "measured_joint_margin_rad"), planned_margin=minimum(traces, "planned_joint_margin_rad"),
                hold_min_clearance_mm=minimum(faults, "hold_clearance_mm"),
                hold_max_drift_mrad=max((row["peak_hold_drift_mrad"] for row in faults), default=None),
                warnings=sum(row["mujoco_warnings"] for row in trials), unsafe=sum(row["unsafe_commands"] for row in trials))


def minimum(rows, key):
    return min((row[key] for row in rows if row.get(key) is not None), default=None)


def maxima(rows, key):
    return {joint: max(row[key][joint] for row in rows) for joint in JOINT_NAMES} if rows else None


def phase_values(summary, key):
    return [phase[key] for phase in summary["phases"].values() if phase.get(key) is not None]


def check(record, summary, backend, calibration, project_pass):
    stats = summary["stats"]
    ideal, noisy = calibration["noise_free"], calibration["noisy"]
    return {
        "G7.1": calibration["pose_count"] == 20 and ideal["translation_mm"] <= .1 and ideal["rotation_deg"] <= .05,
        "G7.2": noisy["translation_mm"] <= 2 and noisy["rotation_deg"] <= .5 and noisy["reprojection_rmse_px"] <= 1
        and len(noisy["loo_per_pose_rmse_px"]) == 20 and np.isfinite(noisy["loo_per_pose_rmse_px"]).all().item(),
        "G7.3": record["requested_backend"] == record["backend"] == backend and not record["fallback_reason"]
        and stats["detected"] == 20 and stats["position_rmse_mm"] <= 3 and stats["position_max_mm"] <= 5 and stats["yaw_max_deg"] <= 3,
        "G7.4": bool(summary["planned_margin"] is not None and summary["planned_margin"] >= 0
                     and summary["planned_clearance_mm"] is not None and summary["planned_clearance_mm"] >= 5
                     and summary["planned_gap_mm"] is not None and summary["planned_gap_mm"] > 0
                     and summary["minimum_sigma"] is not None and summary["minimum_sigma"] > .02
                     and summary["transit_mm"] is not None and summary["transit_mm"] >= 80),
        "G7.5": stats["trials"] == 20 and stats["placed"] >= 18 and stats["limits"] == 0,
        "G7.6": summary["coverage_complete"] and stats["tracking_max_mrad"] is not None and stats["tracking_max_mrad"] <= 5,
        "G7.7": stats["faults"] == stats["holds"] == 5 and stats["unsafe"] == 0
        and all(row["result"] == "NO_GRASP" and row["final_control_zero"] and row["hold_samples"] == 50
                and row["payload_switches"] == 0 and row["hold_clearance_mm"] >= 0 for row in record["faults"]),
        "G7.8": project_pass,
    }


def compare_plans(before, after, backend):
    changes = [left["trial"] for left, right in zip(before["telemetry"], after["telemetry"])
               if left["trial"] != right["trial"] or left["plan_sha256"] != right["plan_sha256"]]
    rows = []
    if changes:
        params = controller()
        for law in CONTROLLERS:
            with (RESULTS / law / backend / "pose_errors.csv").open(newline="") as stream:
                rows.append({int(row["trial"]): [float(row[f"estimate_{axis}_m"]) for axis in "xyz"]
                             for row in csv.DictReader(stream) if row["status"] == "ok"})
        deltas = []
        for trial in changes:
            left, right = [synthesize(transform(source[trial], np.eye(3)), params) for source in rows]
            deltas.append(dict(trial=trial, detected_center_delta_m=float(np.linalg.norm(np.subtract(rows[0][trial], rows[1][trial]))),
                               max_q_delta_rad=float(np.max(abs(left.q - right.q))),
                               max_qd_delta_rad_s=float(np.max(abs(left.qd - right.qd))),
                               max_qdd_delta_rad_s2=float(np.max(abs(left.qdd - right.qdd)))))
    else:
        deltas = []
    return dict(compared_plan_count=min(len(before["telemetry"]), len(after["telemetry"])), digest_differences=deltas)


def verdict(status):
    return "PASS" if status else "FAIL"


def write_table(gates, summaries, calibration, suites):
    ideal, noisy = calibration["noise_free"], calibration["noisy"]
    rows = [
        ("G7.1", "20 poses; <=0.1 mm, <=0.05 deg noise free", f'{calibration["pose_count"]} poses; {ideal["translation_mm"]:.3g} mm, {ideal["rotation_deg"]:.3g} deg', "calibration-only/calibration.json"),
        ("G7.2", "0.5 px jitter; <=2 mm, <=0.5 deg, <=1 px in-fit RMSE; report held-out", f'{noisy["translation_mm"]:.3f} mm, {noisy["rotation_deg"]:.3f} deg, {noisy["reprojection_rmse_px"]:.3f} px; held-out {noisy["loo_rmse_px"]:.3f} px, max pose {max(noisy["loo_per_pose_rmse_px"]):.3f} px', "calibration-only/calibration.json"),
        ("G7.3", "20/20 each; <=3 mm RMSE, <=5 mm max, <=3 deg max yaw", "detector", "pose_errors.csv"),
        ("G7.4", "Accepted in limits; >=5 mm sampled corner clearance; >0 jaw gap; sigma >0.02; transit >=80 mm", "geometry", "grasp_trials.csv; trial_audit.json"),
        ("G7.5", ">=18/20 within 10 mm; zero joint-limit violations; ticket requires frozen CT+I", "placement", "grasp_trials.csv; ../logs/sources.log"),
        ("G7.6", "<=5 mrad over every scored joint, tick and phase", "tracking", "trial_audit.json; gate_summary.json; tracking.svg"),
        ("G7.7", "5/5 HOLD, zero unsafe commands", "faults", "occlusion_stress.csv; trial_audit.json"),
        ("G7.8", "All project tests pass, no installs", suites["project"], "../logs/project.log"),
    ]
    lines = ["# Primary-run gate table", "", "Targets and gate IDs [FROM FILE: `../ARM_A7_perception.md`; Jacobian/transit: `../../A7/check/VERIFY.md`]. Results and counts are [COMPUTED]. Backend order is EGL / NumPy.",
             "", "| Gate | Target | Baseline CT (not frozen) | Revised CT+I (not frozen) | Evidence |", "|---|---|---|---|---|---|"]

    def values(law, kind):
        def format_run(summary):
            stats = summary["stats"]
            if kind == "detector":
                return f'{stats["detected"]}/20, {stats["position_rmse_mm"]:.3f}/{stats["position_max_mm"]:.3f} mm RMSE/max, {stats["yaw_max_deg"]:.3f} deg'
            if kind == "geometry":
                return (f'{stats["accepted"]} accepted; {summary["planned_clearance_mm"]:.3f} mm corner, '
                        f'{summary["planned_gap_mm"]:.3f} mm jaw, sigma {summary["minimum_sigma"]:.5f}, {summary["transit_mm"]:.3f} mm transit')
            if kind == "placement":
                return f'{stats["placed"]}/{stats["trials"]}, {stats["limits"]} violations, max {summary["placement_max_mm"]:.3f} mm'
            if kind == "tracking":
                return f'{stats["tracking_max_mrad"]:.6f} mrad'
            return f'{stats["holds"]}/{stats["faults"]}, {stats["unsafe"]} unsafe'

        if kind not in ("detector", "geometry", "placement", "tracking", "faults"):
            return kind
        return " / ".join(format_run(summaries[law][backend]) for backend in BACKENDS)

    for gate, target, kind, evidence in rows:
        cells = []
        for law in CONTROLLERS:
            status = verdict(all(gates[law][backend][gate] for backend in BACKENDS))
            if gate == "G7.5" and status == "PASS":
                status = "NUMERIC PASS (frozen qualification BLOCKED)"
            cells.append(f"{status}: {values(law, kind)}")
        lines.append(f"| {gate} | {target} | {cells[0]} | {cells[1]} | `{evidence}` |")
    lines.extend(["", "**Original frozen qualification: BLOCKED.** No qualifying `arm4_ctrl` package recovered; the baseline uses PD computed torque.",
                  f'**Revised simulation gates: {verdict(all(all(gates["revised"][back].values()) for back in BACKENDS))}.**',
                  f'**Upstream only:** {suites["upstream"]} [COMPUTED]. **Combined:** {suites["combined"]} [COMPUTED].', ""])
    (RESULTS / "GATES.md").write_text("\n".join(lines))


def main():
    calibration = load(RESULTS / "calibration-only/calibration.json")
    suites = {name: (LOGS / f"{name}.log").read_text().strip().splitlines()[-1] for name in ("project", "upstream", "combined")}
    records, summaries, gates = {law: {} for law in CONTROLLERS}, {law: {} for law in CONTROLLERS}, {law: {} for law in CONTROLLERS}
    for law in CONTROLLERS:
        for backend in BACKENDS:
            folder = RESULTS / law / backend
            if not receipt_pass(f"{law}-{backend}"):
                raise SystemExit(f"Gate assessment unavailable: missing or failed {law}-{backend} receipt")
            records[law][backend] = record = load(folder / "trial_audit.json")
            summaries[law][backend] = summary = summarize(record)
            gates[law][backend] = check(record, summary, backend, load(folder / "calibration.json"), receipt_pass("project"))
    comparison = {back: compare_plans(records["baseline"][back], records["revised"][back], back) for back in BACKENDS}
    write_table(gates, summaries, calibration, suites)
    result = dict(provenance="[COMPUTED]", frozen_qualification="BLOCKED", suite_summaries=suites, gates=gates,
                  plan_comparison=comparison, summaries=summaries)
    (RESULTS / "gate_summary.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")
    revised_pass = all(all(gates["revised"][backend].values()) for backend in BACKENDS)
    print("FROZEN QUALIFICATION: BLOCKED (no qualifying arm4_ctrl)")
    print(f"REVISED SIMULATION [COMPUTED]: {verdict(revised_pass)}")
    for name in ("upstream", "combined"):
        print(f"{name.upper()} SUITE [COMPUTED]: {verdict(receipt_pass(name))}; {suites[name]}")
    if not (revised_pass and receipt_pass("upstream") and receipt_pass("combined")):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
