"""Independently recompute cube/table clearance from raw pose CSV records."""
import argparse
import csv
import json
import math
from collections import defaultdict
from pathlib import Path


def rows(path):
    with path.open(newline="", encoding="utf-8") as stream:
        yield from csv.DictReader(stream)


def rotation_wxyz(w, x, y, z):
    # Normalize explicitly and form the active body-to-world rotation matrix.
    norm = math.sqrt(w * w + x * x + y * y + z * z)
    if not math.isfinite(norm) or norm == 0:
        raise ValueError("invalid quaternion")
    w, x, y, z = (v / norm for v in (w, x, y, z))
    return (
        (1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)),
        (2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)),
        (2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)),
    )


def score(row, half_extent_mm, table_z_mm):
    position_mm = tuple(float(row[f"cube_{axis}_m"]) * 1000 for axis in "xyz")
    quaternion = tuple(float(row[f"cube_q{axis}"]) for axis in ("w", "x", "y", "z"))
    matrix = rotation_wxyz(*quaternion)
    heights = []
    for sx in (-1, 1):
        for sy in (-1, 1):
            for sz in (-1, 1):
                local = (sx * half_extent_mm, sy * half_extent_mm, sz * half_extent_mm)
                world_z = position_mm[2] + sum(matrix[2][i] * local[i] for i in range(3))
                heights.append(world_z - table_z_mm)
    if not all(math.isfinite(value) for value in (*position_mm, *quaternion, *heights)):
        raise ValueError("nonfinite pose or corner")
    return min(heights)


def audit(pose_path, cases_path, half_extent_mm=13.0, table_z_mm=0.0, tolerance_mm=1e-9):
    grouped = defaultdict(list)
    nonfinite = []
    expected_ticks = {}
    actual_ticks = defaultdict(set)
    duplicates = []
    for case in rows(cases_path):
        expected_ticks[case["case"]] = int(case["samples"])
    for row in rows(pose_path):
        case_id = row.get("case", "")
        sample_id = f'{case_id}@{row.get("tick_ms", "")}'
        try:
            tick = int(row["tick_ms"])
        except (ValueError, KeyError):
            nonfinite.append(sample_id)
            continue
        if tick in actual_ticks[case_id]:
            duplicates.append(sample_id)
        actual_ticks[case_id].add(tick)
        try:
            clearance = score(row, half_extent_mm, table_z_mm)
            producer = float(row["cube_corner_mm"])
            arm = float(row["arm_corner_mm"])
            if not math.isfinite(producer) or not math.isfinite(arm):
                raise ValueError("nonfinite existing score field")
            grouped[row["family"]].append((sample_id, clearance, arm))
        except (ValueError, KeyError, OverflowError):
            nonfinite.append(sample_id)

    expected = defaultdict(int)
    expected_family = {}
    for case in rows(cases_path):
        expected[case["family"]] += int(case["samples"])
        expected_family[case["case"]] = case["family"]
    missing = []
    for case, count in expected_ticks.items():
        observed = actual_ticks.get(case, set())
        missing.extend(f"{case}@{tick}" for tick in range(count) if tick not in observed)
        missing.extend(f"{case}@unexpected-{tick}" for tick in observed if tick >= count)

    populations = {}
    for family in sorted(set(expected) | set(grouped)):
        samples = grouped[family]
        violating = [(case, clearance) for case, clearance, _ in samples if clearance < -tolerance_mm]
        populations[family] = {
            "expected_scored_samples": expected[family],
            "raw_pose_samples": len(samples),
            "coverage_percent": 100.0 * len(samples) / expected[family] if expected[family] else None,
            "minimum_cube_table_corner_mm": min((entry[1] for entry in samples), default=None),
            "worst_cube_sample_id": min(samples, key=lambda entry: entry[1])[0] if samples else None,
            "cube_table_violations": len(violating),
            "violating_sample_ids": [case for case, _ in violating],
            "minimum_arm_corner_from_producer_mm": min((entry[2] for entry in samples), default=None),
            "arm_penetrating_samples_from_producer": sum(entry[2] < 0 for entry in samples),
            "missing_sample_ids": [sample for sample in missing if expected_family.get(sample.rsplit("@", 1)[0]) == family],
            "duplicate_sample_ids": [sample for sample in duplicates
                                     if expected_family.get(sample.rsplit("@", 1)[0]) == family],
        }
    return {
        "provenance": "[COMPUTED]",
        "pose_source": str(pose_path),
        "cases_source": str(cases_path),
        "cube_half_extents_mm": [half_extent_mm] * 3,
        "table_plane_world_z_mm": table_z_mm,
        "quaternion_convention": "active body-to-world, scalar-first wxyz",
        "position_convention": "world xyz in metres; scorer converts to millimetres",
        "tolerance_mm": tolerance_mm,
        "rows_with_missing_or_nonfinite_data": len(nonfinite),
        "invalid_sample_ids": nonfinite,
        "missing_sample_ids": missing,
        "duplicate_sample_ids": duplicates,
        "populations": populations,
        "all_coverage_100_percent": all(
            item["coverage_percent"] == 100.0 for item in populations.values()
        ) and not nonfinite and not missing and not duplicates,
        "zero_cube_table_violations": all(
            item["cube_table_violations"] == 0 for item in populations.values()
        ) and not nonfinite,
        "zero_arm_penetration_from_existing_score": all(
            item["arm_penetrating_samples_from_producer"] == 0 for item in populations.values()
        ) and not nonfinite,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--poses", type=Path, default=Path("results/raw_cube_poses.csv"))
    parser.add_argument("--cases", type=Path, default=Path("results/scored_cases.csv"))
    parser.add_argument("--half-extent-mm", type=float, default=13.0)
    parser.add_argument("--table-z-mm", type=float, default=0.0)
    parser.add_argument("--tolerance-mm", type=float, default=1e-9)
    parser.add_argument("--output", type=Path, default=Path("results/independent_geometry_audit.json"))
    args = parser.parse_args()
    result = audit(args.poses, args.cases, args.half_extent_mm, args.table_z_mm, args.tolerance_mm)
    args.output.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    gates_path = args.output.parent / "gates.json"
    if args.output.name == "independent_geometry_audit.json" and gates_path.exists():
        gates = json.loads(gates_path.read_text(encoding="utf-8"))
        gates["gate_table"]["cube_table_geometry"] = {
            "target": "0 independently rescored cube/table corner clearances below -1e-9 mm; 100% raw pose coverage",
            "result": "PASS" if result["all_coverage_100_percent"] and result["zero_cube_table_violations"]
                      and result["zero_arm_penetration_from_existing_score"] else "FAIL",
            "minimum_cube_corner_mm": min(
                (item["minimum_cube_table_corner_mm"] for item in result["populations"].values()
                 if item["minimum_cube_table_corner_mm"] is not None), default=None),
            "worst_sample_ids_by_population": {
                key: value["worst_cube_sample_id"] for key, value in result["populations"].items()
            },
            "raw_pose_coverage_100_percent": result["all_coverage_100_percent"],
            "cube_table_violations": sum(
                item["cube_table_violations"] for item in result["populations"].values()),
            "arm_penetrating_samples_from_existing_score": sum(
                item["arm_penetrating_samples_from_producer"] for item in result["populations"].values()),
            "tolerance_mm": result["tolerance_mm"],
            "evidence": ["results/raw_cube_poses.csv", "results/independent_geometry_audit.json"],
        }
        gates["independent_geometry_audit"] = result
        gates_path.write_text(json.dumps(gates, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print("INDEPENDENT GEOMETRY [COMPUTED]: " + json.dumps({
        "samples": sum(v["raw_pose_samples"] for v in result["populations"].values()),
        "invalid": result["rows_with_missing_or_nonfinite_data"],
        "coverage_100_percent": result["all_coverage_100_percent"],
        "minimum_mm": min((v["minimum_cube_table_corner_mm"] for v in result["populations"].values()
                           if v["minimum_cube_table_corner_mm"] is not None), default=None),
        "violations": sum(v["cube_table_violations"] for v in result["populations"].values()),
        "arm_penetrations_from_score": sum(v["arm_penetrating_samples_from_producer"]
                                           for v in result["populations"].values()),
    }))


if __name__ == "__main__":
    main()
