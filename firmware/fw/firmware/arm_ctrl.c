#include "arm_ctrl.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

static uint8_t finite4(const float v[ARM_NJ])
{
    for (uint32_t j = 0u; j < ARM_NJ; ++j) {
        if (!isfinite(v[j])) {
            return 0u;
        }
    }
    return 1u;
}

ArmCtrlStatus arm_ctrl_step(ArmCtrlMode mode, const ArmDynModel *dyn, const ArmConfig *cfg,
                            const float q[ARM_NJ], const float qd[ARM_NJ],
                            const ArmRef *ref, ArmCtrlOut *out)
{
    if (out == NULL) {
        return ARM_CTRL_ERR_NULL;
    }
    memset(out, 0, sizeof(*out));
    if (dyn == NULL || cfg == NULL || q == NULL || qd == NULL || ref == NULL) {
        return ARM_CTRL_ERR_NULL;
    }
    if (!finite4(q) || !finite4(qd) || !finite4(ref->q) || !finite4(ref->qd) ||
        !finite4(ref->qdd)) {
        return ARM_CTRL_ERR_NONFINITE;
    }

    float raw[ARM_NJ];
    if (mode == ARM_CTRL_COMPUTED_TORQUE) {
        float v[ARM_NJ];
        for (uint32_t j = 0u; j < ARM_NJ; ++j) {
            v[j] = ref->qdd[j] + cfg->ct_kp[j] * (ref->q[j] - q[j]) +
                   cfg->ct_kd[j] * (ref->qd[j] - qd[j]);
        }
        arm_dyn_inverse(dyn, q, qd, v, raw);
    } else {
        float g[ARM_NJ];
        arm_dyn_gravity(dyn, q, g);
        for (uint32_t j = 0u; j < ARM_NJ; ++j) {
            raw[j] = g[j] + cfg->pd_kp[j] * (ref->q[j] - q[j]) +
                     cfg->pd_kd[j] * (ref->qd[j] - qd[j]);
        }
    }
    if (!finite4(raw)) {
        return ARM_CTRL_ERR_NONFINITE;
    }
    for (uint32_t j = 0u; j < ARM_NJ; ++j) {
        const float lim = cfg->tau_max[j];
        float t = raw[j];
        if (t > lim) {
            t = lim;
            out->saturated = (uint8_t)(out->saturated | (1u << j));
        } else if (t < -lim) {
            t = -lim;
            out->saturated = (uint8_t)(out->saturated | (1u << j));
        }
        out->tau_raw[j] = raw[j];
        out->tau[j] = t;
    }
    return ARM_CTRL_OK;
}
