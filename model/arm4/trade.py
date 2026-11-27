"""Conservative actuator screens from executed sizing; all motor inputs ASSUMED.

Supplier values and their provenance are in ACTUATOR_TRADE.md. This is algebraic
screening of separate peak loads/speeds, not an electrical or thermal simulation.
"""
import csv
from pathlib import Path

ROOT = Path(__file__).resolve().parent


def run():
    with (ROOT/"results/torque_summary.csv").open() as f:
        loads = list(csv.DictReader(f))
    rows = []
    for r in loads:
        static = 1.5*float(r["static_peak_Nm"])
        peak = float(r["design_1p5_Nm"])
        rpm = float(r["peak_speed_rpm"])
        # name, rated/holding torque, peak/running torque, motor rpm, efficiency,
        # minimum/maximum candidate reduction. Servo ratio is external only.
        for name, hold, moving, speed, eta, low, high in (
            ("NEMA17", .50, .25, 600, .85, 1, float("inf")),
            ("BLDC_RI50", .58, 1.67, 1090, .80, 6, 10),
            ("ST3215_7p4V", 5*.0980665, 19.5*.0980665, 52, .85, 1, float("inf")),
        ):
            torque_floor = max(static/(hold*eta), peak/(moving*eta))
            floor = max(low, torque_floor)
            ceiling = min(high, speed/rpm)
            rows.append(dict(payload_kg=r["payload_kg"], joint=r["joint"], option=name,
                static_design_Nm=static, peak_design_Nm=peak,
                torque_ratio_floor=torque_floor, candidate_ratio_floor=floor,
                speed_ratio_ceiling=ceiling, output_rpm_at_candidate_floor=speed/floor,
                screen="CANDIDATE_ONLY" if floor <= ceiling else "FAIL_SCREEN",
                assumptions="motor inputs ASSUMED; separate peaks; servo peak uses stall (optimistic)",
                status="COMPUTED"))
    with (ROOT/"results/actuator_screen.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)

    # Sensitivity: the proposed baseline ratio is held fixed while unknown
    # gearbox efficiency changes. No new actuator mass or rotor is substituted.
    sensitivity = []
    for r, ratio in zip([r for r in loads if float(r["payload_kg"]) == 1], [8, 10, 10, 8]):
        for eta in (.7, .8, .9):
            required_cont = 1.5*float(r["static_peak_Nm"])/(eta*ratio)
            required_peak = float(r["design_1p5_Nm"])/(eta*ratio)
            sensitivity.append(dict(joint=r["joint"], ratio_ASSUMED=ratio,
                efficiency_ASSUMED=eta, required_motor_cont_Nm=required_cont,
                required_motor_peak_Nm=required_peak,
                RI50_torque_screen="CANDIDATE_ONLY" if required_cont <= .58
                    and required_peak <= 1.67 else "FAIL_SCREEN", status="COMPUTED"))
    with (ROOT/"results/efficiency_sensitivity.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=sensitivity[0])
        writer.writeheader()
        writer.writerows(sensitivity)
    for row in rows:
        if float(row["payload_kg"]) == 1:
            print(f'{row["joint"]:16} {row["option"]:15} ratio '
                  f'{row["candidate_ratio_floor"]:.2f}..{row["speed_ratio_ceiling"]:.2f} '
                  f'{row["screen"]}')


if __name__ == "__main__":
    run()
