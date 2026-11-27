"""Pure recipe derived from the A2 cycle; planning/execution are I/O adapters."""
import csv
from dataclasses import dataclass

import numpy as np

PICK_SEED = 11025
TRIALS = 20
PICK_JITTER_M = (0.015, 0.025)
AXES = ("yaw", "shoulder", "elbow", "wrist")
LEG_NAMES = ("home_to_above", "above_to_down", "down_to_lift", "lift_to_place", "place_to_home")


@dataclass(frozen=True)
class Recipe:
    home: tuple
    above: tuple
    down: tuple
    lift: tuple
    place: tuple
    dwells: tuple


def load_recipe(path):
    with path.open(newline="") as stream:
        rows = list(csv.DictReader(stream))
    end = {row["segment"]: row for row in rows}

    def pose(leg):
        return tuple(float(end[leg][f"reference_{axis} [COMPUTED]"]) for axis in ("x_m", "y_m", "z_m", "phi_rad"))

    def duration(dwell, previous):
        return float(end[dwell]["time_s [COMPUTED]"]) - float(end[previous]["time_s [COMPUTED]"])

    home = tuple(float(rows[0][f"q_{axis}_rad [COMPUTED]"]) for axis in AXES)
    return Recipe(home, pose(LEG_NAMES[0]), pose(LEG_NAMES[1]), pose(LEG_NAMES[2]), pose(LEG_NAMES[3]),
                  tuple(duration(dwell, leg) if dwell else 0.0
                        for dwell, leg in zip((None, "pickup_dwell", None, "place_dwell", "home_dwell"), LEG_NAMES)))


def pick_positions(recipe, count):
    if count == 1:
        return [recipe.down[:2]]
    if count < 1:
        raise ValueError("trial count must be positive")
    rng = np.random.default_rng(PICK_SEED)
    return recipe.down[:2] + rng.uniform(-np.array(PICK_JITTER_M), PICK_JITTER_M, size=(count, 2))


def cycle_targets(recipe, pick_xy, kin):
    previous = np.asarray(recipe.home)
    for leg, pose, dwell in zip(LEG_NAMES, (recipe.above, recipe.down, recipe.lift, recipe.place, None), recipe.dwells):
        if pose is None:
            target = np.asarray(recipe.home)
        else:
            if leg != "lift_to_place":
                pose = (*pick_xy, *pose[2:])
            candidates = kin.ik(pose)
            positive = candidates[(candidates[:, 2] < 0) &
                                  ((np.cos(candidates[:, 0]) * pose[0] + np.sin(candidates[:, 0]) * pose[1]) > 0)]
            if not len(positive):
                raise ValueError(f"{leg}: no continuous elbow-down, positive-radius branch")
            target = min(positive, key=lambda item: np.linalg.norm(item - previous))
            if not np.allclose(kin.fk(target), pose, atol=1e-9, rtol=0):
                raise ValueError(f"{leg}: analytic IK verification failed")
        yield leg, previous, target, dwell
        previous = target
