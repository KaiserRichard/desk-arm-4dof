"""Replay the frozen A3 corpus and exercise the adapter with actual FIL bytes."""

from collections import Counter
import csv
import ctypes
from dataclasses import asdict
from decimal import Decimal
import hashlib
from itertools import groupby
import json
from pathlib import Path

import mujoco
import numpy as np

import trajectory_adapter as adapter
from vendor.a5b.rig import run_fil as fil


wire = adapter.wire
RESULTS = Path("results")
SOURCE = Path("vendor/a3/live-traced/planned_joint_trajectories.csv")
PROVENANCE = "[COMPUTED]"
ROS_OFFSET = 5 * adapter.SECOND_NS
BRAKE_MASK = 0x06
NAMES = adapter.JOINT_NAMES
TRIAL = "trial [COMPUTED]"
LABEL = lambda key: f"{key} {PROVENANCE}"


def compact(value):
    return json.dumps(value, separators=(",", ":"), allow_nan=False)


def config_for(firmware):
    firmware.init(BRAKE_MASK)
    acceleration, options = firmware.D4(), (ctypes.c_double * 2)()
    get_config = firmware.lib.adapter_motion_config
    get_config.argtypes, get_config.restype = [firmware.D4, ctypes.c_double * 2], None
    get_config(acceleration, options)
    return adapter.NativeConfig(tuple(zip(firmware.pos_min, firmware.pos_max, strict=True)),
                                tuple(firmware.vel_max), tuple(acceleration), *options)


def write_audit(rows):
    fields = list(dict.fromkeys(key for row in rows for key in row))
    with (RESULTS / "path_audit.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def corpus(config, geometry):
    raw = SOURCE.read_bytes().splitlines(keepends=True)
    with SOURCE.open(newline="") as stream:
        inputs = list(csv.DictReader(stream))
    assert len(raw) == len(inputs) + 1
    results, seen, counts = [], set(), Counter()
    for key, group in groupby(enumerate(inputs, 1), lambda item: (item[1][TRIAL], item[1]["leg"])):
        assert key not in seen, f"noncontiguous corpus leg {key}"
        seen.add(key)
        numbered = list(group)
        start, end = numbered[0][0], numbered[-1][0]
        row = {"trial [FROM FILE: vendor/a3/live-traced/planned_joint_trajectories.csv]": key[0], "leg": key[1],
               LABEL("first_data_row"): start, LABEL("last_data_row"): end,
               LABEL("row_count"): len(numbered), LABEL("source_leg_sha256"): hashlib.sha256(b"".join(raw[start:end + 1])).hexdigest()}
        try:
            knots = []
            for _, record in numbered:
                duration = Decimal(record["time_s [COMPUTED]"]) * adapter.SECOND_NS
                if not duration.is_finite() or abs(duration - duration.to_integral_value()) > Decimal(".001"):
                    raise ValueError("time_from_start not an integer nanosecond value")
                vectors = [tuple(float(record[f"{name}_{unit} [COMPUTED]"]) for name in NAMES)
                           for unit in ("rad", "rad_s", "rad_s2")]
                knots.append(adapter.Knot(int(duration.to_integral_value()), *vectors))
            original = adapter.accept_reference(adapter.Trajectory(NAMES, tuple(knots)))
        except ValueError as error:
            row.update(input_accepted=False, converted=False, rejected=True, reasons=compact([str(error)]))
            counts["rejected"] += 1
            results.append(row)
            continue
        candidate = adapter.assess(original, geometry, config, allow_reshape=True)
        converted = candidate.plan is not None
        row.update(input_accepted=True, converted=converted, rejected=not converted, reasons=compact(candidate.reasons))
        row.update({LABEL(name): compact(value) if isinstance(value, list) else value
                    for name, value in candidate.metrics.items()})
        counts["input_accepted"] += 1
        counts["candidates_scored"] += "native_arrival_ns" in candidate.metrics
        counts["converted" if converted else "rejected"] += 1
        results.append(row)
    write_audit(results)
    reasons = Counter(reason for row in results for reason in json.loads(row["reasons"]))
    return {"legs": len(results), "points": len(inputs), "input_accepted": counts["input_accepted"],
            "candidates_scored": counts["candidates_scored"], "converted": counts["converted"],
            "rejected": counts["rejected"], "reason_counts": dict(sorted(reasons.items())),
            "source_sha256": hashlib.sha256(SOURCE.read_bytes()).hexdigest()}


class ReceiptHost(fil.Host):
    def __init__(self, run, script):
        super().__init__(run, script)
        self.rx_ack, self.rx_status = [], None
        self.bootstrap = True
        self.rows = {}
        self.decision = None

    def tick(self, tick):
        self.k = tick
        if self.bootstrap:
            outgoing = super().tick(tick)
            if not self.bootstrap and self.decision is not None:
                assert not outgoing
                outgoing = self.decision.frame
        else:
            self.decision = None
            try:
                next(self.gen)
            except StopIteration:
                self.done = True
            outgoing = self.decision.frame if self.decision else b""
        return self.record(tick, outgoing)

    def record(self, tick, outgoing):
        decision = self.decision
        self.rows[tick] = {"mode": "bootstrap" if self.bootstrap else "adapter",
                           "host_bytes_hex": outgoing.hex(), "firmware_bytes_hex": "",
                           "event": decision.event if decision else "", "receipt_seq": decision.receipt_seq if decision else None,
                           "phase": decision.state.phase if decision else "", "stop_required": decision.state.stop_required if decision else False,
                           "estop_injected": self.run.estop}
        return outgoing

    def feed(self, data):
        self.rows[self.k]["firmware_bytes_hex"] = data.hex()
        for msg, _, stamp, payload in self.deframer.feed(data):
            item = adapter.parse_feedback(msg, stamp, payload)
            if isinstance(item, adapter.Ack):
                self.rx_ack.append(item)
                if self.bootstrap:
                    ack = wire.parse_ack(payload)
                    self.acks[ack["seq"]] = ack
            elif isinstance(item, adapter.Status):
                self.rx_status = item
                self.status = wire.parse_status(payload)
                self.status_rx += 1


def fixture(config, geometry, *, future_ns=0):
    start = tuple(fil.HOME_Q)
    knots = tuple(adapter.Knot(ms * adapter.MS_NS, (start[0] + offset, *start[1:]), adapter.ZERO, adapter.ZERO)
                  for ms, offset in ((0, 0.), (180, .006), (360, .012)))
    source = adapter.accept_reference(adapter.Trajectory(NAMES, knots, future_ns))
    result = adapter.assess(source, geometry, config, allow_reshape=True)
    assert result.plan is not None, result.reasons
    return result.plan


def run_case(firmware, config, geometry, case):
    plan = fixture(config, geometry)

    def script(host, run):
        yield from fil.preamble(host, run, 1, 0.)
        while host.k % fil.HEARTBEAT_MS != 1:
            yield
        host.bootstrap = False
        host.rx_ack.clear()
        initial = host.k
        state = adapter.State(seq=host.seq - 1, last_tx_ms=host.last_tx_ms)
        if case == "cancel_before_dispatch":
            scheduled = fixture(config, geometry, future_ns=ROS_OFFSET + (initial + 15) * adapter.MS_NS)
        else:
            scheduled = plan
        if case == "invalid_goal":
            malformed = adapter.Trajectory(NAMES, (plan.original.knots[0],
                                                   adapter.Knot(0, plan.original.knots[-1].q)))
            try:
                adapter.accept_reference(malformed)
            except ValueError as error:
                run.event("invalid_schema", reason=str(error))
                scheduled = None
            else:
                raise fil.RigError("malformed trajectory was not rejected")
        terminal = None
        for _ in range(700):
            elapsed = host.k - initial
            if case == "native_fault" and elapsed == 50:
                run.estop = True
            cancellation = ((case == "cancel_before_dispatch" and elapsed == 2)
                            or (case == "cancel_in_flight" and elapsed == 50))
            submit = adapter.Submission(0, 1, scheduled) if elapsed == 0 else None
            if case in ("native_fault", "cancel_in_flight", "cancel_before_dispatch") and elapsed == 67:
                submit = adapter.Submission(0, 2, plan)
            host.decision = adapter.step(state, adapter.Clock(host.k, ROS_OFFSET + host.k * adapter.MS_NS, host.k),
                                         submission=submit, status=host.rx_status, acks=tuple(host.rx_ack),
                                         cancel=cancellation, poll=True)
            host.rx_status = None
            host.rx_ack.clear()
            state = host.decision.state
            if host.decision.event == "complete":
                terminal = elapsed
            yield
            if (terminal is not None and elapsed >= terminal + 5) or (case != "native_completion" and elapsed >= 100):
                return
        raise fil.RigError(f"{case}: no measured completion")

    simulation = fil.Run(firmware, case, script, max_s=12., brake_mask=BRAKE_MASK)
    simulation.host = ReceiptHost(simulation, script)
    plant = simulation.plant.model
    assert plant.opt.timestep == adapter.MS_NS / adapter.SECOND_NS
    assert tuple(plant.joint(idx).name for idx in range(plant.njnt)) == NAMES
    simulation.run()
    if simulation.host.error or any(warning.number for warning in simulation.plant.data.warning):
        raise fil.RigError(f"{case}: {simulation.host.error or 'MuJoCo warning'}")
    rows = []
    for row in simulation.rows:
        fields = dict(zip(simulation.COLS, row, strict=True))
        tick = fields["t_ms"]
        rows.append({"case": case, **{LABEL(key): value for key, value in fields.items()},
                     **simulation.host.rows[tick]})
    return rows


def main():
    RESULTS.mkdir(exist_ok=True)
    firmware = fil.Firmware(fil.LIB_PATH)
    config, geometry = config_for(firmware), adapter.Geometry()
    summary = {"provenance": PROVENANCE, "corpus": corpus(config, geometry),
               "integration_blocked": None, "native_audit": "not yet verified"}
    summary["integration_blocked"] = summary["corpus"]["converted"] == 0
    print("CORPUS [COMPUTED]: {legs} legs, {points} rows, {input_accepted} accepted inputs, "
          "{candidates_scored} candidates, {converted} converted, {rejected} rejected".format(**summary["corpus"]), flush=True)
    (RESULTS / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    cases = ("native_completion", "native_fault", "invalid_goal", "cancel_before_dispatch", "cancel_in_flight")
    with (RESULTS / "native_trace.csv").open("w", newline="") as stream:
        writer = None
        for case in cases:
            rows = run_case(firmware, config, geometry, case)
            if writer is None:
                writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
                writer.writeheader()
            writer.writerows(rows)
            print(f"FIL CAPTURE [COMPUTED]: {case}, {len(rows)} tick rows", flush=True)


if __name__ == "__main__":
    main()
