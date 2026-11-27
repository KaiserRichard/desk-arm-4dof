/*
 * ARM_A5 joint control step (port of ARM_A2 a2/control.py raw_torque/step).
 *   PD+G : tau = g(q) + Kp (qr - q) + Kd (qdr - qd)
 *   CT   : tau = M(q) (qddr + Kp (qr - q) + Kd (qdr - qd)) + h(q, qd)
 * Both pass the same per-joint clamp |tau_j| <= tau_max_j. Non-finite inputs or
 * results return zero torque and ARM_CTRL_ERR_NONFINITE (same-sample guard).
 */
#ifndef ARM_CTRL_H
#define ARM_CTRL_H

#include "arm_config.h"
#include "arm_dyn.h"
#include "arm_traj.h"

typedef enum {
    ARM_CTRL_PD_GRAV = 0,
    ARM_CTRL_COMPUTED_TORQUE = 1
} ArmCtrlMode;

typedef enum {
    ARM_CTRL_OK = 0,
    ARM_CTRL_ERR_NONFINITE = 1,
    ARM_CTRL_ERR_NULL = 2
} ArmCtrlStatus;

typedef struct {
    float   tau[ARM_NJ];      /* clamped command */
    float   tau_raw[ARM_NJ];  /* unclamped demand */
    uint8_t saturated;        /* bit j set when joint j was clamped */
} ArmCtrlOut;

ArmCtrlStatus arm_ctrl_step(ArmCtrlMode mode, const ArmDynModel *dyn, const ArmConfig *cfg,
                            const float q[ARM_NJ], const float qd[ARM_NJ],
                            const ArmRef *ref, ArmCtrlOut *out);

#endif /* ARM_CTRL_H */
