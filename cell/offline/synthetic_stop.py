"""Run preregistered synthetic wrist-push STOP probes before scored replay."""

import csv
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent
RIG = ROOT / "inputs/native/rig"
sys.path.insert(0, str(RIG))
import run_fil as rig  # noqa: E402


PLAN = json.loads((ROOT / "synthetic_stop_plan.json").read_text())
OUT = ROOT / "results/synthetic_stop"


def make_script(case):
    def script(host, run):
        yield from rig.preamble(host, run, 1, case["payload_kg"])
        high = run.fw.pos_max[3]
        target = rig.HOME_Q.copy()
        target[3] = high - case["margin_rad"]
        yield from host.cmd(rig.hl.CMD_MOVE_JOINT,
                            rig.hl.p_move_joint(target, 1.0), label="synthetic_near_limit")
        yield from host.wait_idle()
        yield from host.wait_ms(100)
        run.mark("synthetic_push_start")
        start = host.k
        while host.st() != rig.ST_FAULT and host.k - start < 2000:
            run.dist[3] = case["push_nm"] * min(1.0, (host.k - start) / case["ramp_ms"])
            yield
        run.mark("synthetic_fault_seen")
        yield from host.wait_ms(20)
        run.dist[:] = 0.0
        run.mark("synthetic_push_end")
        yield from host.wait_ms(2500)
        run.mark("synthetic_end")
    return script


def summarize(profile, case, run):
    rows = run.arr
    t = run.col("t_ms").astype(int)
    state, phase = run.col("state").astype(int), run.col("fault_phase").astype(int)
    fault_idx = np.flatnonzero(state == rig.ST_FAULT)
    if fault_idx.size == 0:
        raise RuntimeError(f"{profile}/{case['id']}: no native fault")
    trip = int(t[fault_idx[0]])
    post = t >= trip
    q, qd, tau, applied = (run.cols(k) for k in ("q", "qd", "tau_cmd", "tau_applied"))
    lim = run.fw.tau_max
    pos_viol = int(np.count_nonzero((q[post] < run.fw.pos_min) | (q[post] > run.fw.pos_max)))
    speed_viol = int(np.count_nonzero(np.abs(qd[post]) > run.fw.vel_max))
    torque_viol = int(np.count_nonzero((np.abs(tau[post]) > lim + 1e-6) |
                                       (np.abs(applied[post]) > lim + 1e-6)))
    max_wrist_idx = np.argmax(q[post, 3])
    qpost = q[post]
    phases = phase[post]
    result = {
        "provenance": "[COMPUTED]",
        "profile": profile,
        "case": case["id"],
        "payload_kg": case["payload_kg"],
        "fault_ms": trip,
        "fault_reason": int(run.col("reason")[fault_idx[0]]),
        "max_wrist_rad": float(qpost[max_wrist_idx, 3]),
        "wrist_clearance_mrad": float((run.fw.pos_max[3] - qpost[max_wrist_idx, 3]) * 1000),
        "max_abs_speed_rad_s": float(np.max(np.abs(qd[post]))),
        "max_torque_fraction": float(np.max(np.maximum(np.abs(tau[post]), np.abs(applied[post])) / lim)),
        "stop_samples": int(np.count_nonzero(phases == rig.PH_STOP)),
        "position_violations": pos_viol,
        "speed_violations": speed_viol,
        "torque_cap_violations": torque_viol,
        "script_error": run.host.error,
    }
    result["gate_pass"] = bool(result["fault_reason"] == rig.RSN_JOINT_LIMIT and
                               not run.host.error and pos_viol == speed_viol == torque_viol == 0 and
                               result["wrist_clearance_mrad"] >= 0)
    return result


def main():
    OUT.mkdir(parents=True, exist_ok=False)
    all_results = []
    for profile in PLAN["profiles"]:
        lib = ROOT / "build/native" / (
            "libarm_fil.so" if profile == "baseline" else "libarm_fil_tracking.so")
        fw = rig.Firmware(lib)
        for case in PLAN["cases"]:
            run = rig.Run(fw, f"{case['id']}_{profile}", make_script(case)).run()
            result = summarize(profile, case, run)
            all_results.append(result)
            print(f"SYNTHETIC STOP [COMPUTED]: {case['id']} {profile} "
                  f"clearance={result['wrist_clearance_mrad']:.6f} mrad "
                  f"limits={result['position_violations']}/"
                  f"{result['speed_violations']}/{result['torque_cap_violations']} "
                  f"pass={result['gate_pass']}", flush=True)
    with (OUT / "summary.json").open("w") as stream:
        json.dump({"plan": PLAN, "results": all_results}, stream, indent=2)
        stream.write("\n")
    with (OUT / "summary.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=all_results[0].keys())
        writer.writeheader()
        writer.writerows(all_results)
    passed = sum(result["gate_pass"] for result in all_results)
    print(f"SYNTHETIC STOP GATE [COMPUTED]: {passed}/{len(all_results)} profile-cases passed")


if __name__ == "__main__":
    main()
