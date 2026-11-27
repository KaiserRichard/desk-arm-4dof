"""Independently rescore exported CSV evidence and extract the worst cube HOLD."""
from ast import literal_eval
from collections import Counter, defaultdict
import csv
import json
from pathlib import Path
import re
from xml.etree import ElementTree

from .qualify_payload import csv_write


def vector(text):
    return literal_eval(re.sub(r"np\.float64\(([-+0-9.eE]+)\)", r"\1", text))


def records(path):
    with path.open(newline="", encoding="utf-8") as stream:
        yield from csv.DictReader(stream)


def audit(out):
    with (out / "gates.json").open() as stream:
        report = json.load(stream)
    nominal = list(records(out / "nominal.csv"))
    uncertainty = list(records(out / "uncertainty.csv"))
    faults = list(records(out / "faults.csv"))
    cases = nominal + uncertainty + faults
    assert len({row["case"] for row in cases}) == len(cases)
    assert len(uncertainty) == report["populations"]["uncertainty"]["count"]
    assert len(faults) == report["populations"]["faults"]["count"]
    assert all(float(row["plant_kg"]) == float(row["nominal_kg"]) for row in nominal + faults)
    uncertainty_classes = Counter((row["family"], row["task_class"]) for row in uncertainty)
    for row in uncertainty:
        assert abs(float(row["plant_kg"]) / float(row["nominal_kg"]) - 1.) <= .1 + 1e-12
        assert sum(value ** 2 for value in vector(row["com_m"])) <= .005 ** 2 + 1e-12
        assert 0 <= int(row["attach_delay_ms"]) <= 40 and 0 <= int(row["release_delay_ms"]) <= 40
    by_case = {row["case"]: row for row in cases}
    transactions = {}
    last_ticks = {}
    hold_samples = defaultdict(list)
    resets, actual_edges = Counter(), Counter()
    mid_carry_entry_speeds = []
    for row in records(out / "edge_trace.csv"):
        case, tick = row["case"], int(row["tick_ms"])
        assert case in by_case and tick > last_ticks.get(case, -1)
        last_ticks[case] = tick
        request, commit, receipt = (literal_eval(row[key]) if row[key] else None for key in ("request", "commit", "receipt"))
        actual, load = map(float, (row["actual_kg"], row["confirmed_kg"]))
        if request:
            assert tick == request[1] and row["motion"] == "False"
            transactions[case, request[0]] = request, None
        if commit:
            original, prior = transactions[case, commit[0]]
            assert commit[:4] == original and prior is None and tick == commit[4]
            assert max(map(abs, vector(row["measured_qd"]))) <= .02
            assert actual == (float(by_case[case]["plant_kg"]) if commit[2] == "attach" else 0.)
            transactions[case, commit[0]] = original, commit
            actual_edges[case] += 1
        if row["reset"] == "True":
            request, commit = transactions[case, receipt[0]]
            assert receipt == commit and row["motion"] == "False"
            assert request[1] < receipt[4] <= tick <= request[1] + 100
            assert load == (float(by_case[case]["nominal_kg"]) if request[2] == "attach" else 0.)
            resets[case] += 1
        if row["duplicate"] == "True":
            assert row["reset"] == "False"
        if row["phase_to"] == "hold":
            span = hold_samples[case]
            measured = vector(row["measured_q"])
            reference = vector(row["ref_q"])
            assert row["motion"] == row["reset"] == "False" and not any(vector(row["ref_qd"]))
            if not span:
                assert reference == measured and row["abort"] == "True"
                if by_case[case]["scenario"] == "mid_carry":
                    mid_carry_entry_speeds.append(max(map(abs, vector(row["measured_qd"]))))
            else:
                assert row["ref_q"] == span[0]["ref_q"] and int(span[-1]["tick_ms"]) + 1 == tick
                assert row["actual_kg"] == span[0]["actual_kg"] and row["confirmed_kg"] == span[0]["confirmed_kg"]
                assert row["uncertain"] == span[0]["uncertain"] and row["abort"] == "False"
            assert row["integral_before"] == row["integral_after"]
            span.append(row)
    for row in cases:
        case = row["case"]
        assert resets[case] == int(row["resets"]) and actual_edges[case] == int(row["commits"])
        if case in hold_samples:
            span = hold_samples[case]
            assert sum(sample["applied"] == "True" for sample in span) == int(row["hold_steps"]) >= 200
            assert span[-1]["applied"] == "False"
    worst_cube = {}
    for task in ("LIGHT", "HEAVY"):
        candidates = [row for row in faults if row["task_class"] == task and row["hold_cube_corner_mm"]]
        worst = min(candidates, key=lambda row: float(row["hold_cube_corner_mm"]))
        csv_write(out / f"worst_hold_{task.lower()}_cube.csv", hold_samples[worst["case"]])
        worst_cube[task] = dict(case=worst["case"], mm=float(worst["hold_cube_corner_mm"]))
    worst = list(records(out / "worst_uncertainty.csv"))
    assert len(worst) == len({int(sample["tick_ms"]) for sample in worst})
    peak = max(float(row["error_mrad"]) for row in worst)
    assert peak == report["populations"]["uncertainty"]["peak_mrad"]
    ElementTree.parse(out / "payload_interlock.svg")
    result = dict(provenance="[COMPUTED]", cases=len(cases), hold_traces=len(hold_samples), accepted_edges=sum(resets.values()),
                  actual_commits=sum(actual_edges.values()), cube_hold_worst=worst_cube,
                  cube_negative_fault_cases=sum(bool(row["cube_corner_mm"]) and float(row["cube_corner_mm"]) < -1e-9 for row in faults),
                  mid_carry_entry_speed_rad_s=(min(mid_carry_entry_speeds), max(mid_carry_entry_speeds)),
                  uncertainty_classes={"/".join(key): value for key, value in uncertainty_classes.items()})
    (out / "trace_audit.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print("TRACE AUDIT [COMPUTED]: " + json.dumps(result))


if __name__ == "__main__":
    audit(Path("results"))
