"""MuJoCo inverse-dynamics sizing, SI units. Run from the workspace: -m arm4.sizing.

Static bounds are global over the declared joint ranges (see static_peak).
Dynamic peaks cover only MOVES, with dense samples and local time refinement;
they are not a global bound over all possible motions. No motor envelope is run.
"""
from __future__ import annotations

import argparse
import csv
from dataclasses import dataclass
from datetime import datetime, timezone
from html import escape
import itertools
import json
from pathlib import Path
import time

import mujoco
import numpy as np
from scipy.optimize import minimize_scalar

from .model import JOINT_NAMES, LIMITS, load_model

PAYLOADS = (0.0, 0.25, 0.5, 1.0)
MARGIN = 1.5


@dataclass(frozen=True)
class Move:
    name: str
    start_deg: tuple[float, ...]
    end_deg: tuple[float, ...]
    duration_s: float

    @property
    def start(self):
        return np.deg2rad(self.start_deg)

    @property
    def end(self):
        return np.deg2rad(self.end_deg)


MOVES = tuple(
    Move(f"{name}_{duration:g}s", a, b, duration)
    for name, a, b, durations in (
        ("yaw_sweep", (-90, 20, -40, 20), (90, 20, -40, 20), (0.5, 1.0)),
        ("shoulder_lift", (0, -60, 30, 30), (0, 45, 30, -30), (0.5, 1.0)),
        ("fold_extend", (0, 65, -110, 45), (0, 0, 0, 0), (0.5, 1.0)),
        ("wrist_flip", (0, 0, 0, -90), (0, 0, 0, 90), (0.5, 1.0)),
        ("coupled", (-60, -30, 90, -60), (60, 70, -100, 50), (0.75, 1.0)),
    )
    for duration in durations
)


def quintic(move: Move, t: float):
    """Rest-to-rest q, qd, qdd at 0 <= t <= T, without angle wrapping."""
    if not np.isfinite(t) or not 0 <= t <= move.duration_s or move.duration_s <= 0:
        raise ValueError("finite time must be inside a positive-duration move")
    u = t / move.duration_s
    s = 10*u**3 - 15*u**4 + 6*u**5
    sd = (30*u**2 - 60*u**3 + 30*u**4) / move.duration_s
    sdd = (60*u - 180*u**2 + 120*u**3) / move.duration_s**2
    delta = move.end - move.start
    return move.start + s*delta, sd*delta, sdd*delta


def inverse(model, data, q, qd=None, qdd=None):
    """Output-joint torques, with no contacts, passive forces or constraints."""
    data.qpos[:] = q
    data.qvel[:] = 0 if qd is None else qd
    data.qacc[:] = 0 if qdd is None else qdd
    mujoco.mj_inverse(model, data)
    return data.qfrc_inverse.copy()


def _descendant(model, body, ancestor):
    while body:
        if body == ancestor:
            return True
        body = int(model.body_parentid[body])
    return False


def static_peak(model):
    """Exact global |gravity torque| bound, attained at q=(0,0,0,0).

    Each body's CoM is on its local +X axis. Each downstream horizontal
    lever is a sum of nonnegative lengths times cosines, so its magnitude
    is bounded by its straight, horizontal value. Zero is in every range.
    Yaw is vertical and gravity gives exactly zero yaw torque. This proof
    covers every configuration in the joint box, including below the base;
    collision-free/reachable-in-a-room workspace is not being asserted.
    """
    if np.any(LIMITS[:, 0] > 0) or np.any(LIMITS[:, 1] < 0):
        raise ValueError("horizontal witness must be in the workspace")
    for b in range(1, model.nbody):
        if not np.allclose(model.body_ipos[b, 1:], 0, atol=1e-14):
            raise ValueError("static proof requires on-axis CoMs")
        if model.body_ipos[b, 0] < 0:
            raise ValueError("static proof requires nonnegative CoM offsets")
        if b > 1 and (not np.allclose(model.body_pos[b, 1:], 0, atol=1e-14)
                      or model.body_pos[b, 0] < 0):
            raise ValueError("static proof requires nonnegative collinear links")
        if not np.allclose(model.body_quat[b], [1, 0, 0, 0], atol=1e-14):
            raise ValueError("static proof requires identity body orientations")
    data = mujoco.MjData(model)
    data.qpos[:] = 0
    mujoco.mj_forward(model, data)
    bound = np.zeros(4)
    for j in range(1, 4):
        bid = int(model.jnt_bodyid[j])
        bound[j] = sum(
            model.body_mass[b] * (-model.opt.gravity[2])
            * (data.xipos[b, 0] - data.xanchor[j, 0])
            for b in range(1, model.nbody) if _descendant(model, b, bid)
        )
    witness = np.abs(inverse(model, data, np.zeros(4)))
    if not np.allclose(bound, witness, rtol=1e-12, atol=1e-12):
        raise AssertionError("global static bound does not match MuJoCo witness")
    return bound


def static_grid(model, step_deg=15.0):
    """Independent inverse-dynamics grid sanity check; exact proof is above."""
    if not np.isfinite(step_deg) or step_deg <= 0:
        raise ValueError("grid spacing must be finite and positive")
    axes = [np.unique(np.r_[np.linspace(lo, hi, int(np.ceil(
        np.rad2deg(hi-lo)/step_deg))+1), 0.0]) for lo, hi in LIMITS[1:]]
    data = mujoco.MjData(model)
    peaks = np.zeros(4)
    for pitch in itertools.product(*axes):
        peaks = np.maximum(peaks, np.abs(inverse(model, data, (0, *pitch))))
    return peaks, int(np.prod([len(a) for a in axes]))


def move_peak(model, move, samples=201):
    """Sample then refine every observed local |tau| maximum, per joint."""
    if samples < 5:
        raise ValueError("at least 5 time samples required")
    if np.any(move.start < LIMITS[:, 0]) or np.any(move.start > LIMITS[:, 1]) \
            or np.any(move.end < LIMITS[:, 0]) or np.any(move.end > LIMITS[:, 1]):
        raise ValueError("move endpoints outside limits")
    data = mujoco.MjData(model)
    times = np.linspace(0, move.duration_s, samples)
    torques = np.array([inverse(model, data, *quintic(move, t)) for t in times])
    values = np.abs(torques)
    index = np.argmax(values, axis=0)
    peaks = values[index, np.arange(4)].copy()
    peak_times = times[index].copy()
    for j in range(4):
        # Strict on at least one side avoids refining flat zero-torque curves.
        local = np.flatnonzero((values[1:-1, j] >= values[:-2, j])
            & (values[1:-1, j] >= values[2:, j])
            & ((values[1:-1, j] > values[:-2, j])
               | (values[1:-1, j] > values[2:, j]))) + 1
        for k in local:
            result = minimize_scalar(
                lambda t: -abs(inverse(model, data, *quintic(move, t))[j]),
                bounds=(times[k-1], times[k+1]), method="bounded",
                options={"xatol": 1e-12})
            if not result.success:
                raise RuntimeError(f"time refinement failed: {move.name}, joint {j}")
            if -result.fun > peaks[j]:
                peaks[j], peak_times[j] = -result.fun, result.x
    speeds = 1.875 * np.abs(move.end-move.start) / move.duration_s
    return peaks, peak_times, speeds, times, torques


def _csv(path, rows):
    with path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def _plot(path, rows, field, title):
    """Small standalone SVG bar plot: one group per joint, color per payload."""
    colors = ("#94a3b8", "#38bdf8", "#0284c7", "#0f172a")
    width, height, left, top, baseline = 820, 380, 70, 58, 300
    maximum = max(r[field] for r in rows)*1.12 or 1.0
    svg = [f'<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">',
           '<rect width="100%" height="100%" fill="white"/>',
           '<g font-family="sans-serif" font-size="12" fill="#0f172a">',
           f'<text x="{left}" y="25" font-size="17">{escape(title)}</text>',
           f'<text x="{left}" y="45">COMPUTED · output joint torque (N m); horizontal axis: joint</text>']
    for tick in range(6):
        value = maximum*tick/5
        y = baseline-(baseline-top)*tick/5
        svg += [f'<path d="M{left} {y} H790" stroke="#e2e8f0"/>',
                f'<text x="{left-8}" y="{y+4}" text-anchor="end">{value:.2f}</text>']
    for j, name in enumerate(JOINT_NAMES):
        for p, payload in enumerate(PAYLOADS):
            row = next(r for r in rows if r["joint"] == name and r["payload_kg"] == payload)
            x, h = 100+j*174+p*32, row[field]/maximum*(baseline-top)
            svg += [f'<rect x="{x}" y="{baseline-h}" width="26" height="{h}" fill="{colors[p]}"><title>{name}, {payload:g} kg: {row[field]:.6f} N m</title></rect>']
        svg += [f'<text x="{160+j*174}" y="320" text-anchor="middle">{escape(name)}</text>']
    for p, payload in enumerate(PAYLOADS):
        svg += [f'<rect x="{110+p*170}" y="345" width="14" height="14" fill="{colors[p]}"/>',
                f'<text x="{130+p*170}" y="357">payload {payload:g} kg</text>']
    svg += ['</g></svg>']
    path.write_text("\n".join(svg)+"\n", encoding="utf-8")


def run(output, material="pla", samples=201, grid_step_deg=15.0):
    started = time.perf_counter()
    output = Path(output)
    output.mkdir(parents=True, exist_ok=True)
    summary, dynamics, histories = [], [], []
    worst_refinement_delta = 0.0
    grid_count = 0
    for payload in PAYLOADS:
        model = load_model(payload_kg=payload, material=material)
        stat = static_peak(model)
        grid, grid_count = static_grid(model, grid_step_deg)
        if not np.allclose(stat, grid, rtol=1e-11, atol=1e-11):
            raise AssertionError("static grid exceeds bound or misses witness")
        dyn, speed = np.zeros(4), np.zeros(4)
        peak_move, peak_time = [""]*4, np.zeros(4)
        for move in MOVES:
            coarse = move_peak(model, move, samples)
            fine = move_peak(model, move, 2*samples-1)
            peaks, times_peak, velocities, times, torques = fine
            delta = np.abs(fine[0]-coarse[0])
            worst_refinement_delta = max(worst_refinement_delta, float(delta.max()))
            if delta.max() > 1e-5:
                raise AssertionError("dynamic peak resolution did not converge to 1e-5 N m")
            for j, name in enumerate(JOINT_NAMES):
                if peaks[j] >= dyn[j]:
                    dyn[j], peak_move[j], peak_time[j] = peaks[j], move.name, times_peak[j]
                dynamics.append(dict(payload_kg=payload, joint=name, move=move.name,
                    duration_s=move.duration_s, peak_abs_Nm=float(peaks[j]),
                    peak_time_s=float(times_peak[j]), peak_speed_rad_s=float(velocities[j]),
                    refinement_delta_Nm=float(delta[j]), status="COMPUTED"))
            speed = np.maximum(speed, velocities)
            for t, torque in zip(times, torques):
                histories.append(dict(payload_kg=payload, move=move.name, time_s=float(t),
                    **{name+"_Nm": float(torque[j]) for j, name in enumerate(JOINT_NAMES)}))
        for j, name in enumerate(JOINT_NAMES):
            summary.append(dict(payload_kg=payload, joint=name, static_peak_Nm=float(stat[j]),
                static_grid_Nm=float(grid[j]), dynamic_peak_Nm=float(dyn[j]),
                design_1p5_Nm=float(MARGIN*max(stat[j], dyn[j])),
                peak_speed_rad_s=float(speed[j]), peak_speed_rpm=float(speed[j]*30/np.pi),
                dynamic_peak_move=peak_move[j], dynamic_peak_time_s=float(peak_time[j]),
                status="COMPUTED"))
    _csv(output/"torque_summary.csv", summary)
    _csv(output/"dynamic_moves.csv", dynamics)
    _csv(output/"torque_history.csv", histories)
    _csv(output/"moves.csv", [dict(move=m.name, start_deg=json.dumps(m.start_deg),
        end_deg=json.dumps(m.end_deg), duration_s=m.duration_s) for m in MOVES])
    _plot(output/"static_torque.svg", summary, "static_peak_Nm", "Global static peak · declared joint workspace")
    _plot(output/"dynamic_torque.svg", summary, "dynamic_peak_Nm", "Dynamic peak · ten quintic moves only")
    _plot(output/"design_torque.svg", summary, "design_1p5_Nm", "Sizing target · 1.5 × max(static, dynamic)")
    metadata = dict(status="COMPUTED", material=material, mujoco_version=mujoco.__version__,
        completed_utc=datetime.now(timezone.utc).isoformat(),
        wall_time_s=time.perf_counter()-started,
        samples_coarse=samples, samples_fine=2*samples-1, static_grid_states_per_payload=grid_count,
        static_grid_step_deg=grid_step_deg, max_refinement_delta_Nm=worst_refinement_delta,
        payload_model="point mass at tool; zero local inertia", armature="diagonal, assumed 8:1 rotor",
        caveats=["No collisions, gearbox losses, friction, backlash, electrical/thermal limits or flex.",
                 "Dynamic peaks bound these moves only; time refinement is empirical, not a global proof.",
                 "Motor choices require new housing masses, rotor inertias and rerun before acceptance."])
    (output/"metadata.json").write_text(json.dumps(metadata, indent=2)+"\n", encoding="utf-8")
    table = ["# COMPUTED sizing (N m at output joints)", "",
        "**Tóm tắt (COMPUTED):** Mô phỏng động lực học ngược đã chạy cho bốn tải trọng. "
        "Mô-men động chỉ bao phủ các chuyển động đã khai báo; mô-men tĩnh có chặn trên toàn miền khớp.", "",
        "| Payload kg | Joint | Static global | Dynamic moves | 1.5x target | Peak rpm |",
        "|---:|---|---:|---:|---:|---:|"]
    for r in summary:
        table.append(f'| {r["payload_kg"]:g} | {r["joint"]} | {r["static_peak_Nm"]:.4f} | {r["dynamic_peak_Nm"]:.4f} | {r["design_1p5_Nm"]:.4f} | {r["peak_speed_rpm"]:.3f} |')
    table += ["", "**COMPUTED:** Static includes an analytic whole-workspace bound and a MuJoCo witness/grid check.",
              "**COMPUTED:** Dynamic is dense plus locally refined inverse dynamics, with doubled-sample agreement.",
              "**STANDARD PRACTICE:** Torque and speed maxima need not occur together; combining them is conservative screening.",
              "", "## What this teaches", "",
              "**STANDARD PRACTICE:** Inverse dynamics gives tau=M(q)qdd+C(q,qd)qd+g(q). "
              "Yaw can need substantial acceleration torque while its gravity torque is zero. "
              "The assumed 1.5 margin multiplies the greater of the static and dynamic peaks.",
              "", "## Figures", "",
              "![Static](static_torque.svg)", "![Dynamic](dynamic_torque.svg)",
              "![Design target](design_torque.svg)", "",
              "## What the real robot must confirm", "",
              "**UNKNOWN:** Actual masses/CoMs, loaded torque-speed envelope, continuous thermal duty, "
              "gear efficiency/backlash and structural stiffness. No hardware capacity is validated."]
    (output/"TORQUES.md").write_text("\n".join(table)+"\n", encoding="utf-8")
    print("\n".join(table))
    return summary


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path(__file__).parent/"results")
    parser.add_argument("--material", choices=("pla", "petg", "aluminium"), default="pla")
    parser.add_argument("--samples", type=int, default=201)
    parser.add_argument("--grid-step-deg", type=float, default=15.0)
    args = parser.parse_args()
    run(args.output, args.material, args.samples, args.grid_step_deg)
