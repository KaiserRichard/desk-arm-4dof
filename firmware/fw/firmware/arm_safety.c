#include "arm_safety.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

void arm_safety_init(ArmSafety *s)
{
    if (s == NULL) {
        return;
    }
    memset(s, 0, sizeof(*s));
    s->state = ARM_ST_IDLE;
    s->reason = ARM_RSN_POWER_ON;
}

const char *arm_state_name(ArmState st)
{
    switch (st) {
    case ARM_ST_IDLE:   return "IDLE";
    case ARM_ST_ARMED:  return "ARMED";
    case ARM_ST_HOMING: return "HOMING";
    case ARM_ST_RUN:    return "RUN";
    case ARM_ST_FAULT:  return "FAULT";
    default:            return "?";
    }
}

static uint8_t finite_all(const float v[ARM_NJ])
{
    for (uint32_t j = 0u; j < ARM_NJ; ++j) {
        if (!isfinite(v[j])) {
            return 0u;
        }
    }
    return 1u;
}

static uint8_t inside_limits(const ArmConfig *cfg, const float q[ARM_NJ])
{
    for (uint32_t j = 0u; j < ARM_NJ; ++j) {
        if (!(q[j] >= cfg->pos_min[j] && q[j] <= cfg->pos_max[j])) {
            return 0u;
        }
    }
    return 1u;
}

static float max_abs(const float v[ARM_NJ])
{
    float m = 0.0f;
    for (uint32_t j = 0u; j < ARM_NJ; ++j) {
        const float a = fabsf(v[j]);
        m = (a > m) ? a : m;
    }
    return m;
}

static uint8_t over_velocity(const ArmConfig *cfg, const float qd[ARM_NJ])
{
    for (uint32_t j = 0u; j < ARM_NJ; ++j) {
        if (fabsf(qd[j]) > cfg->vel_max[j]) {
            return 1u;
        }
    }
    return 0u;
}

static void go(ArmSafety *s, ArmState st, ArmReason rsn)
{
    if (s->state != st) {
        s->transitions += 1u;
    }
    s->state = st;
    s->reason = rsn;
}

static void fault(ArmSafety *s, ArmReason rsn)
{
    go(s, ARM_ST_FAULT, rsn);
    s->braking = 0u;
    s->homed = 0u;
}

void arm_safety_step(ArmSafety *s, const ArmConfig *cfg, const ArmSafetyIn *in,
                     ArmSafetyActions *act)
{
    if (act == NULL) {
        return;
    }
    memset(act, 0, sizeof(*act));
    if (s == NULL || cfg == NULL || in == NULL) {
        return;
    }

    const uint8_t host_fresh =
        (uint8_t)((in->host_seen != 0u && in->host_age_ms <= cfg->host_timeout_ms) ? 1u : 0u);
    s->host_lost = (uint8_t)((in->host_seen != 0u && host_fresh == 0u) ? 1u : 0u);
    const uint8_t sensors_ok =
        (uint8_t)((in->meas_valid != 0u && finite_all(in->q) && finite_all(in->qd)) ? 1u : 0u);
    const uint8_t at_rest =
        (uint8_t)((sensors_ok != 0u && max_abs(in->qd) <= cfg->rest_vel_rad_s) ? 1u : 0u);
    const uint8_t torque_state =
        (uint8_t)((s->state == ARM_ST_ARMED || s->state == ARM_ST_HOMING ||
                   s->state == ARM_ST_RUN) ? 1u : 0u);

    /* ---- 1. Hard faults (same-tick torque removal) ---- */
    if (s->state != ARM_ST_FAULT) {
        if (in->estop_open != 0u) {
            fault(s, ARM_RSN_ESTOP);
        } else if (torque_state != 0u) {
            if (sensors_ok == 0u) {
                fault(s, ARM_RSN_SENSOR_INVALID);
            } else if (inside_limits(cfg, in->q) == 0u) {
                fault(s, ARM_RSN_JOINT_LIMIT);
            } else if (over_velocity(cfg, in->qd) != 0u) {
                fault(s, ARM_RSN_VEL_LIMIT);
            } else if (in->ctrl_nonfinite != 0u) {
                fault(s, ARM_RSN_NONFINITE);
            } else if (in->sat_ms >= cfg->sat_fault_ms) {
                fault(s, ARM_RSN_TORQUE_SAT);
            } else {
                for (uint32_t j = 0u; j < ARM_NJ; ++j) {
                    if (!(fabsf(in->q[j] - in->q_ref[j]) <= cfg->track_err_max_rad)) {
                        fault(s, ARM_RSN_TRACKING);
                        break;
                    }
                }
            }
        }
    }

    /* ---- 2. Normal transitions ---- */
    switch (s->state) {
    case ARM_ST_FAULT:
        if (torque_state == 0u && in->req_reset != 0u && in->estop_open == 0u &&
            at_rest != 0u) {
            go(s, ARM_ST_IDLE, ARM_RSN_RESET);
            act->capture_hold = 1u;
        }
        break;

    case ARM_ST_IDLE:
        act->capture_hold = 1u; /* reference tracks measurement: bumpless arm */
        if (in->req_arm != 0u && host_fresh != 0u && sensors_ok != 0u &&
            inside_limits(cfg, in->q) != 0u && in->estop_open == 0u) {
            go(s, ARM_ST_ARMED, ARM_RSN_ARM_CMD);
            s->homed = 0u;
        }
        break;

    case ARM_ST_ARMED:
        if (in->req_disarm != 0u && at_rest != 0u) {
            go(s, ARM_ST_IDLE, ARM_RSN_DISARM_CMD);
            s->homed = 0u;
            act->capture_hold = 1u;
        } else if (in->req_home != 0u && host_fresh != 0u) {
            go(s, ARM_ST_HOMING, ARM_RSN_HOME_CMD);
            s->braking = 0u;
            act->start_homing = 1u;
        }
        break;

    case ARM_ST_HOMING:
        if (s->braking != 0u) {
            if (in->traj_idle != 0u) {
                s->braking = 0u;
                go(s, ARM_ST_ARMED, s->reason);
            }
        } else if (host_fresh == 0u) {
            s->braking = 1u;
            s->reason = ARM_RSN_HOST_LOSS;
            act->start_brake = 1u;
        } else if (in->req_stop != 0u) {
            s->braking = 1u;
            s->reason = ARM_RSN_STOP_CMD;
            act->start_brake = 1u;
        } else if (in->traj_idle != 0u && at_rest != 0u) {
            uint8_t near = 1u;
            for (uint32_t j = 0u; j < ARM_NJ; ++j) {
                if (!(fabsf(in->q[j] - cfg->home_q[j]) <= cfg->home_tol_rad)) {
                    near = 0u;
                }
            }
            if (near != 0u) {
                s->homed = 1u;
                go(s, ARM_ST_RUN, ARM_RSN_HOMED);
            }
        }
        break;

    case ARM_ST_RUN:
        if (s->braking != 0u) {
            if (in->traj_idle != 0u) {
                s->braking = 0u;
                go(s, ARM_ST_ARMED, ARM_RSN_HOST_LOSS);
            }
        } else if (host_fresh == 0u) {
            s->braking = 1u;
            s->reason = ARM_RSN_HOST_LOSS;
            act->start_brake = 1u;
        } else if (in->req_disarm != 0u && at_rest != 0u && in->traj_idle != 0u) {
            go(s, ARM_ST_IDLE, ARM_RSN_DISARM_CMD);
            s->homed = 0u;
            act->capture_hold = 1u;
        } else if (in->req_stop != 0u) {
            s->reason = ARM_RSN_STOP_CMD;
            act->start_brake = 1u; /* voluntary stop: stay in RUN, hold */
        }
        break;

    default:
        fault(s, ARM_RSN_NONFINITE);
        break;
    }

    act->torque_enable =
        (uint8_t)((s->state == ARM_ST_ARMED || s->state == ARM_ST_HOMING ||
                   s->state == ARM_ST_RUN) ? 1u : 0u);
    act->accept_moves = (uint8_t)((s->state == ARM_ST_RUN && s->braking == 0u) ? 1u : 0u);
}
