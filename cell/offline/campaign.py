"""Run fixed cohorts in manifest order and checkpoint explicit unrun receipts."""

import argparse
from collections import Counter
from concurrent.futures import ProcessPoolExecutor
import csv
import json
from multiprocessing import get_context
from pathlib import Path
import traceback

import numpy as np

import run_cell as cell

SMOKE = {"N002", "N082", "N162", "N242", "N322", "F001", "F026", "F051", "F076"}


def job_result(job):
    case, injection, output, identity = job
    try:
        return cell.execute(job)
    except Exception as error:
        folder = Path(output) / "errors"
        folder.mkdir(parents=True, exist_ok=True)
        (folder / f"{identity}.txt").write_text(traceback.format_exc().replace(str(cell.ROOT), "."))
        return dict(empty(job), status="error", reason=f"{type(error).__name__}: {error}")


def empty(job):
    case, injection, _, identity = job
    return dict(provenance=cell.PROVENANCE, case_id=identity, parent_id=case["case_id"] if injection else case["pair_id"],
                stratum=case["stratum"], group="native_fault" if injection else case["group"],
                camera_fault=case["fault"]["kind"] if case["fault"] else None, injection=injection,
                task_mass_kg=case["payload_kg"], status="unrun")


def native_jobs(rows, output):
    spec = json.loads((cell.ROOT / "fault_pairs.json").read_text())
    by_id = {row["case_id"]: row for row in rows if row["group"] == "nominal"}
    parents = [by_id[key] for key in spec["parents"]]
    if len(parents) != 5 or len({row["stratum"] for row in parents}) != len(parents):
        raise ValueError("invalid native fault preregistration")
    return [(case, kind, output, f"{case['case_id']}_{kind}") for case in parents for kind in spec["injections"]]


def dump(path, text):
    temp = path.with_suffix(path.suffix + ".tmp")
    temp.write_text(text)
    temp.replace(path)


def compact(value):
    return json.dumps(value, allow_nan=False, separators=(",", ":"), sort_keys=True)


def write_csv(path, rows):
    fields = list(dict.fromkeys(key for row in rows for key in row))
    temp = path.with_suffix(".csv.tmp")
    with temp.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fields)
        writer.writeheader()
        writer.writerows({key: compact(value) if isinstance(value, (dict, list)) else value
                          for key, value in row.items()} for row in rows)
    temp.replace(path)


def tracking_plot(path, rows):
    active = [row for row in rows if "peak_tracking_mrad" in row]
    width, height, left, top, extent = 920, 330, 78, 40, 800
    scale = max([cell.TRACKING_TARGET, *(row["peak_tracking_mrad"] for row in active)]) * 1.08
    axis = 240
    baseline = top + axis
    gate = baseline - axis * cell.TRACKING_TARGET / scale
    dots = []
    for index, row in enumerate(rows):
        if "peak_tracking_mrad" not in row:
            continue
        x = left + extent * index / max(1, len(rows) - 1)
        y = baseline - axis * row["peak_tracking_mrad"] / scale
        color = "#7c4230" if row.get("injection") else "#166a72" if row.get("full_cycle") else "#30343d"
        dots.append(f'<circle cx="{x:.2f}" cy="{y:.2f}" r="2.1" fill="{color}"><title>{row["case_id"]}: '
                    f'{row["peak_tracking_mrad"]:.3f} mrad, {row["peak_phase"]}, {row["peak_joint"]} [COMPUTED]</title></circle>')
    dump(path, f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {width} {height}" font-family="sans-serif">\n'
         f'<rect width="{width}" height="{height}" fill="white"/><text x="{left}" y="25">'
         'Peak measured vs native joint reference (mrad) [COMPUTED]</text>\n'
         f'<path d="M{left} {top}V{baseline}H{left + extent}" fill="none" stroke="#333"/>'
         f'<path d="M{left} {gate}H{left + extent}" stroke="#a13b30" stroke-dasharray="5 4"/>'
         f'<text x="8" y="{gate - 4}">{cell.TRACKING_TARGET:g} mrad</text><text x="{left}" y="310">'
         'Frozen manifest order, then paired native faults. Blank columns have no motion evidence.</text>\n'
         + "\n".join(dots) + "\n</svg>\n")


def summarize(rows, expected, native_expected):
    nominal = [row for row in rows if row["group"] == "nominal"]
    camera = [row for row in rows if row["group"] == "fault"]
    native = [row for row in rows if row["group"] == "native_fault"]
    complete = [row for row in nominal if row.get("full_cycle")]
    ran = [row for row in rows if row["status"] == "ran"]
    tracked = [row for row in ran if "peak_tracking_mrad" in row]
    worst = max(tracked, key=lambda row: row["peak_tracking_mrad"], default={})
    worst_nominal = max((row for row in tracked if row["group"] == "nominal"),
                        key=lambda row: row["peak_tracking_mrad"], default={})
    placement = float(np.mean([row["placement_mm"] for row in complete])) if complete else None
    tool = float(np.mean([row["tool_error_mm"] for row in complete])) if complete else None
    times = np.percentile([row["cycle_s"] for row in complete], [50, 95]).tolist() if complete else [None, None]
    camera_held = sum(row.get("camera_hold_pass", False) for row in camera)
    native_pass = sum(row.get("native_fault_pass", False) for row in native)
    counts = {key: sum(row[key] for row in ran) for key in ("ticks", "joint_violations", "measured_soft_excursions",
              "velocity_violations", "torque_violations", "nonfinite_ticks", "geometry_samples", "geometry_missing",
              "sampled_self_collisions", "motion_frames", "mujoco_warnings", "wire_errors")}
    table_min = min((row["sampled_table_min_mm"] for row in ran if row["sampled_table_min_mm"] is not None), default=None)
    phase_peaks = {}
    for row in tracked:
        for phase, values in row["phase_joint_tracking_mrad"].items():
            slots = phase_peaks.setdefault(phase, {})
            for joint, value in zip(cell.JOINT_NAMES, values, strict=True):
                if joint not in slots or value > slots[joint]["mrad"]:
                    slots[joint] = dict(mrad=value, case_id=row["case_id"])
    unrun = [row["case_id"] for row in rows if row["status"] == "unrun"]
    errors = [row["case_id"] for row in rows if row["status"] == "error"]
    coverage = len(ran) == expected + native_expected
    gates = dict(coverage=coverage, nominal_completion=bool(nominal and len(complete) / len(nominal) >= .95),
                 mean_cube_placement=placement is not None and placement <= 10,
                 cycle_time_reported=all(value is not None for value in times),
                 limits=bool(ran and not any(counts[key] for key in ("joint_violations", "measured_soft_excursions",
                             "velocity_violations", "torque_violations", "nonfinite_ticks"))),
                 sampled_table=table_min is not None and table_min >= 5 and not counts["geometry_missing"],
                 sampled_self_collision=bool(ran and not counts["sampled_self_collisions"] and not counts["geometry_missing"]),
                 native_reference_tracking=bool(worst and worst["peak_tracking_mrad"] <= cell.TRACKING_TARGET),
                 camera_hold=bool(camera and camera_held == len(camera)),
                 paired_native_faults=bool(native and native_pass == len(native)))
    detail = dict(provenance=cell.PROVENANCE, manifest_sha256=cell.MANIFEST_HASH, gates=gates, samples=counts,
                  expected_manifest=expected, expected_native_faults=native_expected, ran=len(ran),
                  unrun_ids=unrun, error_ids=errors, nominal_full_cycles=len(complete), nominal_expected=len(nominal),
                  camera_held=camera_held, camera_expected=len(camera), native_pass=native_pass, native_expected=len(native),
                  stratum_cycles=dict(Counter(row["stratum"] for row in complete)),
                  nominal_noncompletion={row["case_id"]: row.get("reason", row["status"]) for row in nominal if not row.get("full_cycle")},
                  mean_cube_placement_mm=placement, mean_tool_placement_mm=tool, cycle_p50_s=times[0], cycle_p95_s=times[1],
                  sampled_table_min_mm=table_min, tracking_evaluated=len(tracked),
                  tracking_over_target=sum(row["peak_tracking_mrad"] > cell.TRACKING_TARGET for row in tracked),
                  peak_tracking=worst, peak_nominal_tracking=worst_nominal, phase_joint_payload_peaks=phase_peaks)
    return detail


def checkpoint(output, receipts, expected, native_expected, plot=False):
    write_csv(output / "trials.csv", receipts[:expected])
    write_csv(output / "fault_trials.csv", receipts[expected:])
    detail = summarize(receipts, expected, native_expected)
    dump(output / "gates.json", json.dumps(detail, indent=2, allow_nan=False) + "\n")
    if plot:
        tracking_plot(output / "tracking.svg", receipts)
    return detail


def replay(jobs, workers):
    if workers == 1:
        cell.init_worker()
        yield from map(job_result, jobs)
    else:
        with ProcessPoolExecutor(workers, mp_context=get_context("fork"), initializer=cell.init_worker) as pool:
            yield from pool.map(job_result, jobs)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("smoke", "batch"))
    parser.add_argument("--workers", type=int, choices=(1, 2), default=2)
    parser.add_argument("--native", choices=cell.NATIVE_LIBRARIES, default="candidate")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    cell.LIBRARY = cell.NATIVE_LIBRARIES[args.native]
    output = args.output.resolve()
    if not output.is_relative_to(cell.ROOT / "results"):
        parser.error("output must stay under results/")
    if (output / "gates.json").exists():
        parser.error("output already has a gate receipt; choose a fresh output directory")
    output.mkdir(parents=True, exist_ok=True)
    (output / "native_profile.txt").write_text(args.native + "\n")
    rows = cell.cases()
    selected = rows if args.mode == "batch" else [row for row in rows if row["case_id"] in SMOKE]
    native = native_jobs(rows, output)
    jobs = [(row, None, output, row["case_id"]) for row in selected] + native
    receipts = list(map(empty, jobs))
    checkpoint(output, receipts, len(selected), len(native), plot=True)
    try:
        for index, row in enumerate(replay(jobs, args.workers)):
            receipts[index] = row
            if (index + 1) % 10 == 0:
                checkpoint(output, receipts, len(selected), len(native))
                print(f"PROGRESS [COMPUTED]: {index + 1}/{len(jobs)} receipts; last={row['case_id']}", flush=True)
    finally:
        detail = checkpoint(output, receipts, len(selected), len(native), plot=True)
    print(f"CELL [COMPUTED]: ran={detail['ran']}/{len(jobs)}; nominal full cycles="
          f"{detail['nominal_full_cycles']}/{len([r for r in selected if r['group'] == 'nominal'])}; "
          f"camera HOLD={detail['camera_held']}/{detail['camera_expected']}; native faults="
          f"{detail['native_pass']}/{len(native)}; unrun={len(detail['unrun_ids'])}; errors={len(detail['error_ids'])}")
    print("GATES [COMPUTED]: " + ", ".join(f"{name}={'PASS' if value else 'FAIL'}" for name, value in detail["gates"].items()))
    return int(not all(detail["gates"].values()))
