"""Deterministic CT+I diagnostics outside the camera acceptance corpus."""
import argparse
import json

import mujoco
import numpy as np

from a2.control import Reference, State, safety_transition
from a2.trajectory import DT, progress
from arm4.model import JOINT_NAMES
from .control_rev import CONTROLLER_ID, Memory, settings, step
from .grasp_planner import PLACE, controller, hold_reference, positive_ik
from .scene import Scene, transform

FIXED = (-.12, -.20, .11)
EXCURSION = np.array([.24, .11, -.19, .07])


def fixture(label, commanded, actual, motion):
    params = settings(controller().limits)
    home = positive_ik(FIXED)
    scene = Scene()
    scene.configure(home, transform(PLACE, np.eye(3)))
    scene.set_payload(actual)
    initial = State(tuple(scene.data.qpos), tuple(scene.data.qvel))
    armed = safety_transition(initial.mode, initial, params.limits, "arm")
    mode = safety_transition(armed, initial, params.limits, "start")
    memory = Memory()
    peak = np.zeros_like(home)
    clipped_ticks = 0
    duration = .85
    samples = round(duration / DT) + 1
    for index in range(samples):
        if motion:
            pos, rate, accel = progress(index / (samples - 1), duration)
            ref = Reference(tuple(home + pos * EXCURSION), tuple(rate * EXCURSION), tuple(accel * EXCURSION))
        else:
            ref = hold_reference(home)
        peak = np.maximum(peak, abs(scene.data.qpos - ref.q))
        output = step(memory, State(tuple(scene.data.qpos), tuple(scene.data.qvel), mode), ref, commanded, params)
        if not output.valid:
            raise ValueError(f"invalid controller output in {label} at tick {index}")
        memory = output.memory
        clipped_ticks += int(output.raw != output.torque)
        if index < samples - 1:
            scene.data.ctrl[:] = output.torque
            mujoco.mj_step(scene.model, scene.data)
    return dict(fixture=label, configuration_provenance="[ASSUMED]", commanded_payload_kg=commanded,
                actual_payload_kg=actual, duration_s=duration, sampled_ticks=samples, clipped_ticks=clipped_ticks,
                peak_mrad=dict(zip(JOINT_NAMES, peak * 1000)), peak_tracking_mrad=float(peak.max() * 1000),
                final_tracking_mrad=float(np.max(abs(scene.data.qpos - ref.q)) * 1000), result_provenance="[COMPUTED]")


def diagnostics():
    return [fixture("fixed_unloaded", 0., 0., False), fixture("fixed_loaded", .50, .50, False),
            fixture("independent_nominal_motion", .25, .25, True),
            fixture("independent_fixed_mismatch", .25, .37, False),
            fixture("independent_motion_mismatch", .25, .37, True)]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.parse_args()
    print(json.dumps(dict(controller=CONTROLLER_ID, cases=diagnostics()), indent=2))


if __name__ == "__main__":
    main()
