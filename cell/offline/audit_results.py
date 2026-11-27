"""Cross-check ordered receipts and independently audit the retained trace witnesses."""

import argparse
from collections import Counter
import csv
import json
from pathlib import Path
import struct

import numpy as np

import campaign
import run_cell as cell


def csv_rows(path):
    with path.open(newline="") as stream:
        return list(csv.DictReader(stream))


def open_trace(root, identity):
    base = root / "traces" / identity
    with np.load(base.with_suffix(".npz"), allow_pickle=False) as archive:
        arrays = {key: archive[key] for key in archive.files}
    return arrays, json.loads(base.with_suffix(".json").read_text())


def parity(first, second):
    rows = cell.cases()
    expected = [row["case_id"] for row in rows if row["case_id"] in campaign.SMOKE]
    expected_native = [identity for _, _, _, identity in campaign.native_jobs(rows, second)]
    for csv_name, ids in (("trials.csv", expected), ("fault_trials.csv", expected_native)):
        left = csv_rows(first / csv_name)
        right = csv_rows(second / csv_name)
        assert [row["case_id"] for row in left] == [row["case_id"] for row in right] == ids
        for first_row, second_row in zip(left, right, strict=True):
            assert first_row.pop("trace", None) == second_row.pop("trace", None)
            assert first_row == second_row and first_row["status"] == "ran", first_row["case_id"]
    for identity in (*expected, *expected_native):
        left, left_events = open_trace(first, identity)
        right, right_events = open_trace(second, identity)
        assert left_events == right_events and left.keys() == right.keys(), identity
        assert all(np.array_equal(left[key], right[key]) for key in left), identity
    print(f"PARITY [COMPUTED]: {len(expected)}/{len(expected)} fixed manifest rows and "
          f"{len(expected_native)}/{len(expected_native)} paired faults match receipts, tick arrays and wire events")


def audit_trace(root, row):
    codec, fil = cell.codec, cell.fil
    identity = row["case_id"]
    data, trace = open_trace(root, identity)
    matrix = data["ticks"]
    columns = list(data["columns"])

    def col(name):
        return matrix[:, columns.index(name)]

    def joint(prefix):
        return np.column_stack([col(f"{prefix}{index}") for index in range(len(cell.JOINT_NAMES))])

    assert np.array_equal(col("t_ms"), np.arange(len(matrix))) and len(matrix) == int(row["ticks"]), identity
    fw = fil.Firmware(cell.LIBRARY)
    fw.init(fil.mechanics.LOAD_BRAKES)
    for values, floor, ceil in ((joint("q"), fw.pos_min, fw.pos_max), (joint("qref"), fw.pos_min, fw.pos_max),
                                (joint("qd"), -fw.vel_max, fw.vel_max), (joint("qdref"), -fw.vel_max, fw.vel_max),
                                (joint("tau_cmd"), -fw.tau_max, fw.tau_max),
                                (joint("tau_applied"), -fw.tau_max, fw.tau_max)):
        assert np.all((values >= floor) & (values <= ceil)), identity
    geometry = data["geometry"]
    assert geometry[0, 0] == 0 and geometry[-1, 0] == col("t_ms")[-1], identity
    assert geometry[:, [1, 3]].min() >= 5 and geometry[:, [2, 4]].min() > 0, identity
    acks = {ack["seq"]: ack for messages in trace["acks"].values() for ack in messages}
    tx = {frame["seq"]: frame for messages in trace["wire_tx"].values() for frame in messages}
    events, marks = trace["events"], trace["marks"]
    if row["peak_tracking_mrad"]:
        active = ~np.isin(data["phase"], ("idle", "startup"))
        error = abs(joint("q") - joint("qref")) * 1000
        assert error[active].max() == float(row["peak_tracking_mrad"]), identity
    if row["camera_fault"]:
        assert row["camera_hold_pass"] == "True" and tx and not acks, identity
        assert all(frame["msg"] == codec.CMD_STATUS for frame in tx.values()), identity
        assert np.all(col("state") == fil.ST_IDLE) and not joint("tau_applied").any(), identity
        return 0
    complete = {event["seq"]: event for event in events if event["what"] == "complete"}
    durations = {event["seq"]: event for event in events if event["what"] == "applied_duration"}
    dispatches = [event for event in events if event["what"] == "dispatch"]
    unexpected = []
    for event in dispatches:
        seq = event["seq"]
        payload = tx[seq]
        *target, requested = struct.unpack("<5f", bytes.fromhex(payload["payload"]))
        named = dict(zip(event["names"], event["positions"], strict=True))
        assert target == np.asarray([named[name] for name in cell.JOINT_NAMES], dtype=np.float32).tolist(), identity
        ack = acks[seq]
        assert ack["code"] == 0 and ack["msg"] == payload["msg"] == codec.CMD_MOVE_JOINT, identity
        assert requested <= ack["duration"] + 2e-6 and ack["firmware_us"] == payload["host_us"], identity
        assert ack["duration"] == durations[seq]["duration_s"], identity
        if seq not in complete:
            unexpected.append((seq, target))
            continue
        evidence = complete[seq]
        assert evidence["status"]["time_ms"] > payload["host_us"] // 1000 + round(ack["duration"] * 1000), identity
        assert evidence["status"]["depth"] == 0 and evidence["status"]["state"] == fil.ST_RUN, identity
        assert np.max(abs(np.asarray(evidence["actual_rad"]) - target)) <= cell.preflight.COMPLETION_RAD, identity
        assert np.max(abs(np.asarray(evidence["actual_rad_s"]))) <= cell.preflight.COMPLETION_SPEED, identity
    # The mode-switch/arm ACKs have no duration; ARMED HOME must still have measured completion.
    homing = next(event for event in complete.values() if event["phase"] == "poweron_home")
    assert acks[homing["seq"]]["msg"] == codec.CMD_HOME and acks[homing["seq"]]["duration"] == 0, identity
    attach = next(event for event in events if event["what"] == "attach")
    mass = float(row["task_mass_kg"])
    assert attach["sim_mass_kg"] == attach["command_mass_kg"] == attach["readback_mass_kg"] == mass, identity
    for event in (event for event in events if event["what"] in {"attach", "detach"}):
        ack = acks[event["seq"]]
        assert ack["msg"] == codec.CMD_PAYLOAD and ack["code"] == 0 and ack["firmware_us"] // 1000 < event["status_ms"], identity
        assert bytes.fromhex(tx[event["seq"]]["payload"]) == codec.p_payload(event["command_mass_kg"]), identity
    if row["injection"]:
        trip = int(row["trip_ms"])
        inject = marks["injection"]
        returned = marks["link_or_switch_return"]
        assert len(unexpected) == 2 and unexpected[-1][0] == int(row["queued_seq"]), identity
        assert not np.any(np.max(abs(joint("qref")[trip:] - unexpected[-1][1]), axis=1) <= 2e-6), identity
        assert np.all(col("state")[trip:] == fil.ST_FAULT), identity
        if row["injection"] == "estop":
            assert trip == inject and np.all(col("reason")[trip:] == fil.RSN_ESTOP), identity
            assert np.all(col("fault_phase")[trip:] == fil.PH_OFF) and np.all(joint("tau_cmd")[trip:] == 0), identity
            assert np.all(joint("tau_applied")[trip:] == 0), identity
        else:
            host_ticks = [frame["host_us"] // 1000 for frame in tx.values()]
            assert not any(inject <= tick < returned for tick in host_ticks), identity
            assert 150 < trip - max(tick for tick in host_ticks if tick < inject) <= 152, identity
            assert np.all(col("reason")[trip:] == fil.RSN_HOST_LOSS) and col("fault_phase")[-1] == fil.PH_BRAKED, identity
        probe = [frame for frame in tx.values() if frame["host_us"] // 1000 >= returned and frame["msg"] in cell.MOTION]
        assert len(probe) == 2 and all(acks[frame["seq"]]["code"] == 2 for frame in probe), identity
        assert not any(frame["msg"] == codec.CMD_ARM and frame["payload"] == "02" for frame in tx.values()), identity
    elif row["full_cycle"] == "True":
        assert not unexpected, identity
        release = next(event for event in events if event["what"] == "detach")
        assert release["sim_mass_kg"] == release["command_mass_kg"] == release["readback_mass_kg"] == 0, identity
        cube = np.asarray(release["tool_pose"]) @ np.asarray(attach["tool_to_cube"])
        assert np.allclose(cube, release["cube_pose"], rtol=0, atol=1e-12), identity
        assert abs(np.linalg.norm(cube[:3, 3] - cell.planner.PLACE) * 1000 - float(row["placement_mm"])) < 1e-10, identity
        assert max(complete.values(), key=lambda event: event["t_ms"])["phase"] == "return_home", identity
        assert np.max(abs(joint("q")[-1] - fil.HOME_Q)) <= cell.preflight.COMPLETION_RAD, identity
    return len(complete)


def audit_campaign(root):
    rows = cell.cases()
    truth_csv = csv_rows(root / "trials.csv")
    native_csv = csv_rows(root / "fault_trials.csv")
    assert [row["case_id"] for row in rows] == [row["case_id"] for row in truth_csv]
    assert [job[3] for job in campaign.native_jobs(rows, root)] == [row["case_id"] for row in native_csv]
    for expected, observed in zip(rows, truth_csv, strict=True):
        assert observed["stratum"] == expected["stratum"] and float(observed["task_mass_kg"]) == expected["payload_kg"]
        assert observed["parent_id"] == (expected["pair_id"] or "")
    gates = json.loads((root / "gates.json").read_text())
    assert gates["manifest_sha256"] == cell.MANIFEST_HASH
    assert gates["unrun_ids"] == [row["case_id"] for row in truth_csv + native_csv if row["status"] == "unrun"]
    assert gates["error_ids"] == [row["case_id"] for row in truth_csv + native_csv if row["status"] == "error"]
    assert gates["ran"] == sum(row["status"] == "ran" for row in truth_csv + native_csv)
    assert gates["nominal_full_cycles"] == sum(row["full_cycle"] == "True" for row in truth_csv)
    assert gates["camera_held"] == sum(row["camera_hold_pass"] == "True" for row in truth_csv)
    assert gates["native_pass"] == sum(row["native_fault_pass"] == "True" for row in native_csv)
    traces = [row for row in truth_csv + native_csv if row.get("trace")]
    checks = sum(audit_trace(root, row) for row in traces)
    print(f"AUDIT [COMPUTED]: {len(truth_csv)} ordered manifest receipts; {len(native_csv)} paired receipts; "
          f"{len(traces)} retained traces; {checks} measured command completions checked")


def diagnose(root):
    scores = json.loads((root / "gates.json").read_text())
    worst = scores["peak_tracking"]
    data, _ = open_trace(root, worst["case_id"])
    tick = worst["peak_tick_ms"]
    joint = cell.JOINT_NAMES.index(worst["peak_joint"])
    columns = list(data["columns"])
    samples = data["ticks"]
    fw = cell.fil.Firmware(cell.LIBRARY)
    fw.init(cell.fil.mechanics.LOAD_BRAKES)
    context = {prefix: float(samples[tick, columns.index(f"{prefix}{joint}")])
               for prefix in ("q", "qref", "qd", "qdref", "tau_cmd", "tau_applied")}
    context["signed_ref_minus_actual_mrad"] = (context["qref"] - context["q"]) * 1000
    context["wrist_command_over_cap"] = abs(context["tau_cmd"]) / fw.tau_max[joint]
    receipt_rows = csv_rows(root / "trials.csv") + csv_rows(root / "fault_trials.csv")
    moving = [row for row in receipt_rows if row.get("peak_tracking_mrad")]
    phase = Counter(row["peak_phase"] for row in moving)
    joints = Counter(row["peak_joint"] for row in moving)
    by_mass = Counter(row["peak_sim_mass_kg"] for row in moving)
    table = {phase: max((dict(info, joint=joint) for joint, info in entries.items()), key=lambda info: info["mrad"])
             for phase, entries in scores["phase_joint_payload_peaks"].items()}
    print(json.dumps(dict(provenance=cell.PROVENANCE, worst_case=worst["case_id"], worst_phase=worst["peak_phase"],
                          worst_joint=worst["peak_joint"], worst_tick_ms=tick, worst_sim_mass_kg=worst["peak_sim_mass_kg"],
                          **context, peak_case_count_by_phase=phase, peak_case_count_by_joint=joints,
                          peak_case_count_by_mass=by_mass, worst_joint_by_phase_and_mass=table), indent=2, allow_nan=False))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_subparsers(dest="mode", required=True)
    compare = modes.add_parser("parity")
    compare.add_argument("serial", type=Path)
    compare.add_argument("parallel", type=Path)
    audit = modes.add_parser("batch")
    audit.add_argument("results", type=Path)
    diagnosis = modes.add_parser("diagnose")
    diagnosis.add_argument("results", type=Path)
    args = parser.parse_args()
    if args.mode == "parity":
        parity(args.serial, args.parallel)
    elif args.mode == "batch":
        audit_campaign(args.results)
    else:
        diagnose(args.results)
