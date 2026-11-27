import json

import numpy as np
import pytest

import run_cell as cell
from development import run_fixture


def test_profiles_keep_runtime_caps_abi_and_brake_timing():
    firmwares = [cell.fil.Firmware(path) for path in cell.NATIVE_LIBRARIES.values()]
    for firmware in firmwares:
        firmware.init(cell.fil.mechanics.LOAD_BRAKES)
    baseline, candidate = firmwares
    for name in ("tau_max", "vel_max", "pos_min", "pos_max", "engage_ms", "release_ms", "ramp_ms"):
        np.testing.assert_array_equal(getattr(candidate, name), getattr(baseline, name))
    assert candidate.lib.arm_fil_init2(0, cell.fil.mechanics.LOAD_BRAKES, 0) == baseline.lib.arm_fil_init2(
        0, cell.fil.mechanics.LOAD_BRAKES, 0)


@pytest.mark.parametrize("fixture", json.loads(
    (cell.ROOT / "development_plan.json").read_text())["fixtures"], ids=lambda fixture: fixture["id"])
def test_candidate_tracks_synthetic_segments(fixture):
    rows = list(run_fixture(cell.NATIVE_LIBRARIES["candidate"], "candidate", fixture))
    assert {"poweron_home", "outbound", "return_home"} <= {row["phase"] for row in rows}
    assert all(row["peak_mrad"] <= cell.TRACKING_TARGET and row["torque_fraction"] < 1
               and row["speed_fraction"] <= 1 and row["position_violations"] == 0 for row in rows)

