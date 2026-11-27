"""Export the live demo's fixed-seed cases for the in-process benchmark."""
import csv
from pathlib import Path

from arm4_bringup.cycle import TRIALS, cycle_targets, load_recipe, pick_positions
from arm4_description.reference import NAMES, load_reference


def main():
    root = Path(__file__).resolve().parents[1]
    recipe = load_recipe(root / "src/arm4_bringup/inputs/reference_cycle.csv")
    kin = load_reference(root / "src/arm4_description/inputs")
    output = root / "results"
    output.mkdir(exist_ok=True)
    with (output / "scenarios.csv").open("w", newline="") as stream:
        writer = csv.writer(stream, lineterminator="\n")
        writer.writerow(("trial [COMPUTED]", "pick_x_m [COMPUTED]", "pick_y_m [COMPUTED]", "leg",
                         *(f"{end}_{name}_rad [COMPUTED]" for end in ("start", "goal") for name in NAMES)))
        for trial, position in enumerate(pick_positions(recipe, TRIALS), 1):
            for leg, start, goal, _ in cycle_targets(recipe, position, kin):
                writer.writerow((trial, *position, leg, *start, *goal))
    print(f"Scenarios: {TRIALS} seeded pick locations [COMPUTED]")


if __name__ == "__main__":
    main()
