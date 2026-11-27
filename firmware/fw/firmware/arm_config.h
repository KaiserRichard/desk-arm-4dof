/*
 * ARM_A5 joint controller: shared configuration.
 *
 * Pure C11, zero HAL/RTOS dependencies, zero dynamic memory (WBR core rule).
 * Joint order everywhere: 0 base_yaw, 1 shoulder_pitch, 2 elbow_pitch, 3 wrist_pitch.
 * Units: rad, rad/s, rad/s^2, N m, kg, s, ms.
 */
#ifndef ARM_CONFIG_H
#define ARM_CONFIG_H

#include <stdint.h>

#define ARM_NJ 4u
#define ARM_DT_S 0.001f        /* 1 kHz control tick [ASSUMED, requested] */
#define ARM_DT_MS 1u

typedef struct {
    float    pos_min[ARM_NJ];   /* soft limits = model range shrunk by soft_margin */
    float    pos_max[ARM_NJ];
    float    vel_max[ARM_NJ];   /* fault threshold, [FROM FILE] A2 caps */
    float    acc_max[ARM_NJ];   /* planning ceiling, [FROM FILE] A2 (ASSUMED there) */
    float    tau_max[ARM_NJ];   /* per-joint clamp, [FROM FILE] A2 caps */
    float    pd_kp[ARM_NJ];
    float    pd_kd[ARM_NJ];
    float    ct_kp[ARM_NJ];
    float    ct_kd[ARM_NJ];
    float    home_q[ARM_NJ];
    float    soft_margin_rad;   /* 0.05 rad [ASSUMED] */
    float    plan_fraction;     /* 0.80 of vel/acc caps for moves [FROM FILE] A2 reserve */
    float    homing_fraction;   /* 0.30 of vel/acc caps for homing [ASSUMED] */
    float    brake_fraction;    /* 0.80 of acc cap for controlled stops [ASSUMED] */
    float    track_err_max_rad; /* 0.20 rad tracking-error fault [ASSUMED] */
    float    home_tol_rad;      /* 0.01 rad homing arrival [ASSUMED] */
    float    rest_vel_rad_s;    /* 0.05 rad/s "at rest" for reset/disarm [ASSUMED] */
    float    pose_tol_m;        /* 1e-3 m FK cross-check of Pi IK [ASSUMED] */
    float    pose_tol_rad;      /* 1e-3 rad [ASSUMED] */
    float    payload_max_kg;    /* 1.0 kg A1 design payload [FROM FILE] */
    float    min_segment_s;     /* 0.05 s shortest move [ASSUMED] */
    uint32_t host_timeout_ms;   /* 150 ms [FROM FILE] WBR safety_fsm host_timeout_ms */
    uint32_t sat_fault_ms;      /* 100 ms continuous saturation -> FAULT [ASSUMED] */
    uint32_t status_period_ms;  /* 10 ms status telemetry [ASSUMED] */
} ArmConfig;

/* Fill defaults from the generated model tables (arm_model_tables.h). */
void arm_config_default(ArmConfig *cfg);

#endif /* ARM_CONFIG_H */
