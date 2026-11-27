"""Output-side gearbox drag and finite, spring-applied holding brakes."""

import numpy as np

GEAR_RATIO = np.array([8.0, 10.0, 10.0, 8.0])  # [FROM FILE: ACTUATOR_TRADE.md]
ROTOR_INERTIA = 2.5e-5  # kg m² [FROM FILE: rig/arm4/model.py]
ROTOR_VISCOUS = 5e-4  # N m s/rad, passive motor-side drag [ASSUMED]
OUTPUT_VISCOUS = np.array([0.015, 0.050, 0.050, 0.015])  # N m s/rad [ASSUMED]
OUTPUT_COULOMB = np.array([0.020, 0.035, 0.035, 0.015])  # N m [ASSUMED]
BRAKE_TORQUE = np.array([0.0, 12.0, 6.0, 0.0])  # N m [ASSUMED]
LOAD_BRAKES = 0b0110  # [FROM FILE: fw/firmware/arm_config.h]


class BrakeBank:
    def __init__(self, model, fitted, engage_ms, release_ms):
        self.model = model
        self.fitted = fitted
        self.delay = {False: engage_ms, True: release_ms}
        self.released = False
        self.command = False
        self.changed_ms = 0
        self.step(0, 0)

    def step(self, tick_ms, release_mask):
        if self.fitted and release_mask not in (0, self.fitted):
            raise ValueError("brake bank expects a common command for all fitted joints")
        command = bool(release_mask & self.fitted)
        if command != self.command:
            self.command = command
            self.changed_ms = tick_ms
        if tick_ms - self.changed_ms >= self.delay[command]:
            self.released = command
        engaged = 0 if self.released else self.fitted
        enabled = np.array([bool(engaged & (1 << joint)) for joint in range(len(BRAKE_TORQUE))])
        self.model.dof_frictionloss[:] = OUTPUT_COULOMB + enabled * BRAKE_TORQUE
        return engaged
