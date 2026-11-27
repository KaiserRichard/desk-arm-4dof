#!/usr/bin/python3
"""Aggregate genuine child statuses separately from action and endpoint receipts."""
import argparse
import json
from pathlib import Path

from arm4_bringup.audit import audit_live
from arm4_bringup.cycle import LEG_NAMES, TRIALS
from arm4_bringup.lifecycle import STOP_ORDER


def evaluate(root, label, idle):
    output = root / label
    receipt_path = output / "component_exits.json"
    component = json.loads(receipt_path.read_text())
    children = set(STOP_ORDER) | {"spawner"}
    if not idle:
        children.add("demo")
    component["abnormal_exits [COMPUTED]"] = sum(
        component["children"].get(name, {}).get("event_exit_code [COMPUTED]") != 0 for name in children)
    component["escalation_signals [COMPUTED]"] = sum(item["signal"] != "SIGINT" for item in component["signals"])
    component["passed"] = component["clean"] and set(component["children"]) == children
    print(f"{label}: LIFECYCLE clean={component['passed']}, exits="
          f"{[component['children'].get(name, {}).get('event_exit_code [COMPUTED]') for name in sorted(children)]}, "
          f"escalations={component['escalation_signals [COMPUTED]']} [COMPUTED]", flush=True)
    if idle:
        return component, None
    try:
        motion = audit_live(output)
    except (OSError, ValueError, KeyError) as exc:
        motion = {"passed": False, "error": str(exc)}
    if motion.get("passed"):
        count = TRIALS * len(LEG_NAMES)
        print(f"{label}: MOTION {motion['cycles_passed [COMPUTED]']}/{TRIALS} cycles, "
              f"{motion['executions_accepted_and_succeeded [COMPUTED]']}/{count} executions, "
              f"{motion['fresh_endpoints_within_tolerance [COMPUTED]']}/{count} fresh endpoints, "
              f"max error {motion['max_endpoint_error_rad [COMPUTED]']:.9g} rad [COMPUTED]", flush=True)
    else:
        print(f"{label}: MOTION failed: {motion}", flush=True)
    return component, motion


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--single")
    parser.add_argument("--idle", action="store_true")
    parser.add_argument("--suite-label", default="suite")
    args = parser.parse_args()
    root = Path("results")
    runs = [(args.single, args.idle or args.single == "idle")] if args.single else [
        ("idle", True), ("direct-first", False), ("direct-second", False), (args.suite_label, False)]
    components, motions = {}, {}
    for label, idle in runs:
        try:
            component, motion = evaluate(root, label, idle)
        except (OSError, ValueError, KeyError) as exc:
            component, motion = {"passed": False, "error": str(exc)}, None
            print(f"{label}: missing or invalid lifecycle receipt: {exc}", flush=True)
        components[label] = component
        if not idle:
            motions[label] = motion or {"passed": False, "error": "missing motion audit"}
    if args.single:
        if motions and (root / args.single).is_dir():
            (root / args.single / "live_audit.json").write_text(json.dumps(motions[args.single], indent=2) + "\n")
    else:
        (root / "component_exits.json").write_text(json.dumps(components, indent=2) + "\n")
        (root / "live_audit.json").write_text(json.dumps(motions, indent=2) + "\n")
    return 0 if all(result["passed"] for result in [*components.values(), *motions.values()]) else 1


if __name__ == "__main__":
    raise SystemExit(main())
