"""Rescore saved corpus coverage and native receipts without running the FSM."""

from collections import Counter, defaultdict
import csv
import hashlib
from itertools import groupby
import json
from pathlib import Path
import struct

import numpy as np

from vendor.a5b.rig import host_link as wire
from vendor.a5b.rig.arm4 import kin
from trajectory_adapter import Geometry


ROOT = Path("results")
INPUT = Path("vendor/a3/live-traced/planned_joint_trajectories.csv")
TRIAL = "trial [FROM FILE: vendor/a3/live-traced/planned_joint_trajectories.csv]"


def computed(key):
    return f"{key} [COMPUTED]"


def rows(path):
    with path.open(newline="") as stream:
        return list(csv.DictReader(stream))


def number(row, key, cast=float):
    return cast(row[computed(key)])


def check_corpus(summary):
    source = rows(INPUT)
    spans = list(groupby(enumerate(source, 1), lambda item: (item[1]["trial [COMPUTED]"], item[1]["leg"])))
    scored = rows(ROOT / "path_audit.csv")
    assert len(spans) == len(scored) == summary["legs"] == 100
    assert len({key for key, _ in spans}) == len(spans)
    assert hashlib.sha256(INPUT.read_bytes()).hexdigest() == summary["source_sha256"]
    raw = INPUT.read_bytes().splitlines(keepends=True)
    cursor, outcomes, reasons = 1, Counter(), Counter()
    for row in scored:
        start, end = number(row, "first_data_row", int), number(row, "last_data_row", int)
        assert start == cursor and end >= start and number(row, "row_count", int) == end - start + 1
        cursor = end + 1
        assert row[computed("source_leg_sha256")] == hashlib.sha256(b"".join(raw[start:end + 1])).hexdigest()
        assert all((item["trial [COMPUTED]"], item["leg"]) == (row[TRIAL], row["leg"]) for item in source[start - 1:end])
        failures = json.loads(row["reasons"])
        for outcome in ("input_accepted", "converted", "rejected"):
            outcomes[outcome] += row[outcome] == "True"
        assert (row["converted"] == "True") == (not failures) == (row["rejected"] == "False")
        if not failures:
            assert row["input_accepted"] == "True"
            for curve in ("original", "native"):
                assert number(row, f"{curve}_table_min_mm") >= 5
                assert number(row, f"{curve}_self_hits", int) == 0
        reasons.update(failures)
    assert cursor == len(source) + 1 == summary["points"] + 1
    assert all(summary[key] == count for key, count in outcomes.items()) and dict(reasons) == summary["reason_counts"]
    assert [(row[TRIAL], row["leg"]) for row in scored] == [key for key, _ in spans]

    action_path = INPUT.parents[1] / "live-traced-actions.jsonl"
    action_rows = defaultdict(dict)
    for line in action_path.read_text().splitlines():
        event = json.loads(line)
        key = (str(event["trial [COMPUTED]"]), event["leg"])
        assert event["event"] not in action_rows[key]
        action_rows[key][event["event"]] = event
    assert list(action_rows) == [key for key, _ in spans]
    for (_, leg), events in action_rows.items():
        for prefix in ("plan", f"execute {leg}"):
            assert events[f"{prefix} acceptance"]["accepted"]
            result = events[f"{prefix} result"]
            assert (result["ros_action_status [COMPUTED]"], result["moveit_error_code [COMPUTED]"]) == (4, 1)
        assert "post-action joint state" in events

    summary["omitted_or_replaced_rows"] = 0
    summary["traced_mock_action_legs_with_receipts"] = len(action_rows)
    for metric in ("original_duration_ns", "shaped_duration_ns", "duration_delta_ns", "joint_delta_rad",
                   "joint_phase_delta_rad", "tcp_delta_m", "tcp_phase_delta_m", "velocity_delta_rad_s",
                   "acceleration_delta_rad_s2", "original_table_min_mm", "native_table_min_mm", "native_self_min_mm"):
        values = [number(row, metric) for row in scored if row.get(computed(metric))]
        if values:
            summary[f"{metric}_range"] = [min(values), max(values)]


def decode(row, key):
    data = bytes.fromhex(row[key])
    if not data:
        return []
    frames = data.split(b"\0")
    assert frames.pop() == b"" and all(frames)
    return [wire.decode_frame(frame) for frame in frames]


def joint_vector(row, stem):
    return np.array([number(row, f"{stem}{joint}") for joint in range(4)])


def paired_receipts(records):
    commands, acknowledgments, statuses, events = {}, {}, {}, defaultdict(list)
    seq, latest_fw = 0, -1
    for tick, row in sorted(records.items()):
        if row["event"]:
            events[row["event"]].append((tick, int(row["receipt_seq"]) if row["receipt_seq"] else None))
        for msg, cmd_seq, stamp, payload in decode(row, "host_bytes_hex"):
            assert cmd_seq > seq and stamp == tick * 1000
            seq = cmd_seq
            if row["mode"] == "adapter":
                commands[cmd_seq] = (tick, msg, payload)
        for msg, tx_seq, stamp, payload in decode(row, "firmware_bytes_hex"):
            assert tx_seq > latest_fw and stamp == tick * 1000
            latest_fw = tx_seq
            if msg == wire.MSG_ACK:
                ack = wire.parse_ack(payload)
                assert ack["seq"] not in acknowledgments
                acknowledgments[ack["seq"]] = (tick, ack)
            elif msg == wire.MSG_STATUS:
                status = wire.parse_status(payload)
                assert status["time_ms"] == tick and tick not in statuses
                statuses[tick] = status
            else:
                raise AssertionError(f"unexpected TX message {msg}")
    return commands, acknowledgments, statuses, events


def verify_native():
    groups = defaultdict(dict)
    for row in rows(ROOT / "native_trace.csv"):
        tick = number(row, "t_ms", int)
        assert tick == len(groups[row["case"]])
        groups[row["case"]][tick] = row
    assert set(groups) == {"native_completion", "native_fault", "cancel_in_flight", "cancel_before_dispatch", "invalid_goal"}
    results, unsafe = {}, 0
    geometry = Geometry()
    for case, records in groups.items():
        commands, acknowledgments, statuses, events = paired_receipts(records)
        motion = [sequence for sequence, item in commands.items() if item[1] in
                  (wire.CMD_MOVE_JOINT, wire.CMD_MOVE_POSE, wire.CMD_HOME)]
        assert all(commands[sequence][1] in (wire.CMD_MOVE_JOINT, wire.CMD_STOP, wire.CMD_STATUS) for sequence in commands)
        dispatch = [(commands[sequence][0], sequence) for sequence in motion]
        assert dispatch == events["dispatch"]
        cutoffs = [tick for event in ("cancel_interlock", "hold_reject_goal", "native_fault",
                                     "invalid_or_uncertified_goal") for tick, _ in events[event]]
        cutoffs += [tick for tick, row in records.items() if row["estop_injected"] == "True"]
        unsafe += sum(bool(cutoffs) and tick >= min(cutoffs) for tick, _ in dispatch)
        matched = []
        for tick, sequence in dispatch:
            _, msg, payload = commands[sequence]
            returned, ack = acknowledgments[sequence]
            q_and_duration = struct.unpack("<5f", payload)
            assert ack["msg"] == msg and ack["seq"] == sequence and ack["code"] == 0 and returned == tick
            assert ack["duration"] == q_and_duration[-1] == struct.unpack("<f", struct.pack("<f", .180))[0]
            assert (returned + 1, sequence) in events["native_accepted"]
            matched.append(dict(seq=sequence, dispatch_ms=tick, native_ack_ms=returned, duration_s=ack["duration"],
                                target_rad=q_and_duration[:-1]))
        results[case] = {"ticks": len(records), "adapter_motion_frames": len(motion), "matched_receipts": matched,
                         "unsafe_emissions": sum(bool(cutoffs) and tick >= min(cutoffs) for tick, _ in dispatch)}
        stops = [(sequence, item[0]) for sequence, item in commands.items() if item[1] == wire.CMD_STOP]
        if case in ("native_fault", "cancel_in_flight"):
            assert len(matched) == len(stops) == len(events["hold_reject_goal"]) == 1 and not events["complete"]
            sequence, stop_tick = stops[0]
            stop_ack = acknowledgments[sequence]
            assert stop_ack[0] == stop_tick and stop_ack[1]["seq"] == sequence and stop_ack[1]["msg"] == wire.CMD_STOP
            assert stop_ack[1]["code"] == 0
            assert all(row["phase"] in ("hold", "") for tick, row in records.items() if tick >= stop_tick)
            results[case].update(stop_seq=sequence, stop_ms=stop_tick, queued_rejections=len(events["hold_reject_goal"]))
            if case == "native_fault":
                fault_tick = min(cutoffs)
                assert events["native_fault"][0][0] == fault_tick + 1
                assert all(number(row, "state", int) == 4 and number(row, "reason", int) == 9
                           and not joint_vector(row, "tau_cmd").any() and not joint_vector(row, "tau_applied").any()
                           for tick, row in records.items() if tick >= fault_tick)
                results[case].update(fault_ms=fault_tick, native_reason=9)
        elif case in ("invalid_goal", "cancel_before_dispatch"):
            assert not motion and not stops and not events["complete"]
            expected = "invalid_or_uncertified_goal" if case == "invalid_goal" else "cancel_interlock"
            assert len(events[expected]) == 1
        else:
            assert len(matched) == 2 and not stops and len(events["complete"]) == 1
            finish, sequence = events["complete"][0]
            assert sequence == motion[-1] and dispatch[1][0] - dispatch[0][0] == 183
            measures = [stamp for stamp in statuses if dispatch[-1][0] + 180 <= stamp < finish]
            assert measures and finish - max(measures) <= 5
            sample_tick = max(measures)
            actual = statuses[sample_tick]
            target = matched[-1]["target_rad"]
            assert actual["state"] == 3 and actual["depth"] == 0 and actual["flags"] & wire.FLAG_TRAJ_IDLE
            np.testing.assert_allclose(actual["q_ref"], target, atol=2e-6, rtol=0)
            np.testing.assert_allclose(actual["q"], joint_vector(records[sample_tick], "q"), atol=1e-7, rtol=0)
            np.testing.assert_allclose(actual["qd"], joint_vector(records[sample_tick], "qd"), atol=1e-7, rtol=0)
            endpoint_error = float(max(abs(np.array(actual["q"]) - target)))
            rest_speed = max(abs(value) for value in actual["qd"])
            assert endpoint_error <= .005 and rest_speed <= .05 and finish <= dispatch[0][0] + 560
            tracking, tool_tracking, clearances, separations = [], [], [], []
            for tick in range(dispatch[0][0], finish + 1):
                measured = joint_vector(records[tick], "q")
                desired = joint_vector(records[tick], "qref")
                assert np.isfinite([measured, desired]).all()
                tracking.append(float(max(abs(measured - desired))))
                tool_tracking.append(float(np.linalg.norm(kin.fk(measured)[:3] - kin.fk(desired)[:3])))
                for point in (measured, desired):
                    assert np.all(kin.LIMITS[:, 0] <= point) and np.all(point <= kin.LIMITS[:, 1])
                    clearance, separation = geometry.sample(point)
                    clearances.append(clearance)
                    separations.append(separation)
            assert min(clearances) >= .005 and min(separations) > 0
            results[case].update(completion_ms=finish, measured_sample_ms=sample_tick, measured_q_rad=actual["q"],
                                 measured_qd_rad_s=actual["qd"], endpoint_error_rad=endpoint_error,
                                 rest_speed_rad_s=rest_speed, native_ref_joint_peak_error_rad=max(tracking),
                                 native_ref_tool_peak_error_m=max(tool_tracking), table_min_mm=min(clearances) * 1000,
                                 self_min_mm=min(separations) * 1000)
    assert unsafe == 0
    return results, unsafe


def main():
    path = ROOT / "summary.json"
    summary = json.loads(path.read_text())
    check_corpus(summary["corpus"])
    cases, unsafe = verify_native()
    summary.update(native_audit="verified", native=cases, unsafe_adapter_motion_emissions=unsafe)
    path.write_text(json.dumps(summary, indent=2, allow_nan=False) + "\n")
    print(f"COVERAGE [COMPUTED]: {summary['corpus']['legs']} ordered legs, {summary['corpus']['points']} rows, "
          f"{summary['corpus']['omitted_or_replaced_rows']} omitted/replaced rows")
    print(f"NATIVE AUDIT [COMPUTED]: {len(cases)} cases, {len(cases['native_completion']['matched_receipts'])} "
          f"matched completion-path ACKs, 1 measured completion, 1 native fault, {unsafe} unsafe motion emissions")


if __name__ == "__main__":
    main()
