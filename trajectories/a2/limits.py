"""Load actuator targets from the local, byte-identical A1 input snapshot.

Hardware envelope is provisional. Acceleration has no A1 actuator rating:
use the largest A1 sized-move acceleration as an assumed planning ceiling.
"""
import csv
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from arm4.model import JOINT_NAMES, LIMITS
from arm4.sizing import MOVES

ROOT = Path(__file__).resolve().parents[1]


@dataclass(frozen=True)
class Limits:
    position: tuple
    velocity: tuple
    acceleration: tuple
    torque: tuple


def actuator_limits():
    with (ROOT / "inputs/a1/results/torque_summary.csv").open() as stream:
        rows = [r for r in csv.DictReader(stream) if float(r["payload_kg"]) == 1.]  # [FROM FILE]
    by_joint = {r["joint"]: r for r in rows}
    targets = [float(by_joint[n]["design_1p5_Nm"]) for n in JOINT_NAMES]
    speeds = [float(by_joint[n]["peak_speed_rad_s"]) for n in JOINT_NAMES]
    # RI50 peak, reductions, efficiency [FROM FILE]: ACTUATOR_TRADE.md.
    # Yaw/shoulder use the stronger-channel output design targets [FROM FILE].
    targets[2:] = [1.67 * 10 * .80, 1.67 * 8 * .80]
    # Analytic quintic acceleration factor [COMPUTED]; ceiling policy [ASSUMED].
    accelerations = np.max([
        (10 / np.sqrt(3)) * np.abs(m.end - m.start) / m.duration_s**2
        for m in MOVES], axis=0)
    return Limits(tuple(map(tuple, LIMITS)), tuple(speeds),
                  tuple(accelerations), tuple(targets))
