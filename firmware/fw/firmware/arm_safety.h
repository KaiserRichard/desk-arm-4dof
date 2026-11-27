/*
 * ARM_A5 safety supervisor (IDLE, ARMED, HOMING, RUN, FAULT).
 *
 * Structured like WBR firmware/safety_fsm.[ch]: a pure step function over an
 * explicit SafetyInputs-style struct, returning state + reason + action flags.
 * The caller (arm_app) owns the trajectory and torque output.
 *
 *  IDLE   torque off. arm request + host fresh + sensors valid + inside soft limits -> ARMED.
 *  ARMED  torque on, holds captured position with gravity compensation.
 *         home request (host fresh) -> HOMING. disarm (at rest) -> IDLE.
 *  HOMING follows a slow quintic to home_q. Arrival -> RUN.
 *         host loss or stop request -> controlled brake -> ARMED.
 *  RUN    accepts move commands. host loss -> controlled brake -> ARMED (holding).
 *         disarm (at rest, queue empty) -> IDLE.
 *  FAULT  torque off, latched. reset request + e-stop closed + sensors valid + at rest -> IDLE.
 *
 * Hard faults from any non-FAULT state (same tick, torque zero): e-stop open,
 * invalid sensors, soft joint limit, velocity limit, non-finite control, tracking
 * error, continuous torque saturation. Like WBR, e-stop always removes torque at once.
 */
#ifndef ARM_SAFETY_H
#define ARM_SAFETY_H

#include "arm_config.h"

typedef enum {
    ARM_ST_IDLE = 0,
    ARM_ST_ARMED = 1,
    ARM_ST_HOMING = 2,
    ARM_ST_RUN = 3,
    ARM_ST_FAULT = 4
} ArmState;

typedef enum {
    ARM_RSN_NONE = 0,
    ARM_RSN_POWER_ON = 1,
    ARM_RSN_ARM_CMD = 2,
    ARM_RSN_DISARM_CMD = 3,
    ARM_RSN_HOME_CMD = 4,
    ARM_RSN_HOMED = 5,
    ARM_RSN_HOST_LOSS = 6,
    ARM_RSN_STOP_CMD = 7,
    ARM_RSN_RESET = 8,
    ARM_RSN_ESTOP = 9,
    ARM_RSN_JOINT_LIMIT = 10,
    ARM_RSN_VEL_LIMIT = 11,
    ARM_RSN_TORQUE_SAT = 12,
    ARM_RSN_TRACKING = 13,
    ARM_RSN_SENSOR_INVALID = 14,
    ARM_RSN_NONFINITE = 15
} ArmReason;

typedef struct {
    uint8_t  estop_open;      /* 1 = wired e-stop chain open (WBR PD7 style) */
    uint8_t  meas_valid;      /* 1 = all joint feedback fresh and plausible */
    float    q[ARM_NJ];
    float    qd[ARM_NJ];
    float    q_ref[ARM_NJ];   /* reference used on the previous tick */
    uint32_t host_age_ms;     /* time since last valid host frame */
    uint8_t  host_seen;       /* 1 = at least one valid host frame since boot */
    uint8_t  ctrl_nonfinite;  /* 1 = previous control step returned non-finite */
    uint32_t sat_ms;          /* consecutive ms with any joint clamped */
    uint8_t  traj_idle;       /* 1 = trajectory queue empty and not moving */
    uint8_t  req_arm;
    uint8_t  req_disarm;
    uint8_t  req_home;
    uint8_t  req_stop;
    uint8_t  req_reset;
} ArmSafetyIn;

typedef struct {
    ArmState  state;
    ArmReason reason;
    uint8_t   braking;     /* controlled stop in progress (HOMING/RUN) */
    uint8_t   host_lost;   /* host timeout currently active */
    uint8_t   homed;       /* homing completed since last arm */
    uint32_t  transitions;
} ArmSafety;

typedef struct {
    uint8_t torque_enable;  /* 1 = control torque may be sent */
    uint8_t capture_hold;   /* 1 = reset trajectory to measured q */
    uint8_t start_homing;   /* 1 = plan the homing segment now */
    uint8_t start_brake;    /* 1 = replace motion by a controlled stop now */
    uint8_t accept_moves;   /* 1 = move commands may be queued */
} ArmSafetyActions;

void arm_safety_init(ArmSafety *s);
void arm_safety_step(ArmSafety *s, const ArmConfig *cfg, const ArmSafetyIn *in,
                     ArmSafetyActions *act);
const char *arm_state_name(ArmState st);

#endif /* ARM_SAFETY_H */
