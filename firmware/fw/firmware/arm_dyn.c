#include "arm_dyn.h"

#include "arm_model_tables.h" /* only translation unit that includes the tables */

#include <math.h>
#include <string.h>

void arm_config_default(ArmConfig *cfg)
{
    if (cfg == NULL) {
        return;
    }
    memset(cfg, 0, sizeof(*cfg));
    cfg->soft_margin_rad = 0.05f;
    for (uint32_t j = 0u; j < ARM_NJ; ++j) {
        cfg->pos_min[j] = ARM_TAB_POS_MIN[j] + cfg->soft_margin_rad;
        cfg->pos_max[j] = ARM_TAB_POS_MAX[j] - cfg->soft_margin_rad;
        cfg->vel_max[j] = ARM_TAB_VEL_MAX[j];
        cfg->acc_max[j] = ARM_TAB_ACC_MAX[j];
        cfg->tau_max[j] = ARM_TAB_TAU_MAX[j];
        cfg->pd_kp[j] = ARM_TAB_PD_KP[j];
        cfg->pd_kd[j] = ARM_TAB_PD_KD[j];
        cfg->ct_kp[j] = ARM_TAB_CT_KP[j];
        cfg->ct_kd[j] = ARM_TAB_CT_KD[j];
    }
    /* Home (-30, 65, -100, 35) deg [FROM FILE] ARM_A2 make_cycle (ASSUMED there). */
    cfg->home_q[0] = -0.523598776f;
    cfg->home_q[1] = 1.13446401f;
    cfg->home_q[2] = -1.74532925f;
    cfg->home_q[3] = 0.610865238f;
    cfg->plan_fraction = 0.80f;
    cfg->homing_fraction = 0.30f;
    cfg->brake_fraction = 0.80f;
    cfg->track_err_max_rad = 0.20f;
    cfg->home_tol_rad = 0.01f;
    cfg->rest_vel_rad_s = 0.05f;
    cfg->pose_tol_m = 1.0e-3f;
    cfg->pose_tol_rad = 1.0e-3f;
    cfg->payload_max_kg = 1.0f;
    cfg->min_segment_s = 0.05f;
    cfg->host_timeout_ms = 150u;
    cfg->sat_fault_ms = 100u;
    cfg->status_period_ms = 10u;
}

void arm_dyn_init(ArmDynModel *m, float payload_kg, float mass_scale)
{
    if (m == NULL) {
        return;
    }
    if (!(payload_kg >= 0.0f) || !isfinite(payload_kg)) {
        payload_kg = 0.0f;
    }
    if (!(mass_scale > 0.0f) || !isfinite(mass_scale)) {
        mass_scale = 1.0f;
    }
    memset(m, 0, sizeof(*m));
    for (uint32_t i = 0u; i < 3u; ++i) {
        m->mass[i] = ARM_TAB_MASS[i] * mass_scale;
        for (uint32_t a = 0u; a < 3u; ++a) {
            m->inertia[i][a] = ARM_TAB_INERTIA[i][a] * mass_scale;
        }
    }
    float c2 = ARM_TAB_COMX[2];
    if (payload_kg > 0.0f) {
        const float m_old = m->mass[2];
        const float m_new = m_old + payload_kg;
        const float c_new = (m_old * c2 + payload_kg * ARM_TAB_LENGTH[2]) / m_new;
        const float d_old = c2 - c_new;
        const float d_pay = ARM_TAB_LENGTH[2] - c_new;
        const float offset = m_old * d_old * d_old + payload_kg * d_pay * d_pay;
        m->inertia[2][1] += offset;
        m->inertia[2][2] += offset;
        m->mass[2] = m_new;
        c2 = c_new;
    }
    m->coef[0][0] = ARM_TAB_COMX[0];
    m->coef[1][0] = ARM_TAB_LENGTH[0];
    m->coef[1][1] = ARM_TAB_COMX[1];
    m->coef[2][0] = ARM_TAB_LENGTH[0];
    m->coef[2][1] = ARM_TAB_LENGTH[1];
    m->coef[2][2] = c2;
    m->yaw_izz = ARM_TAB_YAW_IZZ * mass_scale;
    m->armature = ARM_TAB_ARMATURE * mass_scale;
    m->gravity = ARM_TAB_GRAVITY;
    m->payload_kg = payload_kg;
}

typedef struct {
    float theta[3];
    float x[3][3];
    float z[3][3];
    float radial[3];
    float dr[3][3];
    float dh[3][3];
} ArmGeom;

static void geom(const ArmDynModel *m, const float q[ARM_NJ], ArmGeom *gm)
{
    float acc = 0.0f;
    for (uint32_t k = 0u; k < 3u; ++k) {
        acc += q[k + 1u];
        gm->theta[k] = acc;
    }
    for (uint32_t k = 0u; k < 3u; ++k) {
        const float c = cosf(gm->theta[k]);
        const float s = sinf(gm->theta[k]);
        for (uint32_t i = 0u; i < 3u; ++i) {
            gm->x[i][k] = m->coef[i][k] * c;
            gm->z[i][k] = m->coef[i][k] * s;
        }
    }
    for (uint32_t i = 0u; i < 3u; ++i) {
        gm->radial[i] = gm->x[i][0] + gm->x[i][1] + gm->x[i][2];
        for (uint32_t j = 0u; j < 3u; ++j) {
            float sdr = 0.0f;
            float sdh = 0.0f;
            for (uint32_t k = j; k < 3u; ++k) {
                sdr -= gm->z[i][k];
                sdh += gm->x[i][k];
            }
            gm->dr[i][j] = sdr;
            gm->dh[i][j] = sdh;
        }
    }
}

void arm_dyn_terms(const ArmDynModel *m, const float q[ARM_NJ], const float qd[ARM_NJ],
                   float mass_matrix[ARM_NJ][ARM_NJ], float bias[ARM_NJ])
{
    ArmGeom gm;
    geom(m, q, &gm);

    float omega[3];
    float acc = 0.0f;
    for (uint32_t k = 0u; k < 3u; ++k) {
        acc += qd[k + 1u];
        omega[k] = acc;
    }

    for (uint32_t a = 0u; a < ARM_NJ; ++a) {
        for (uint32_t b = 0u; b < ARM_NJ; ++b) {
            mass_matrix[a][b] = 0.0f;
        }
        mass_matrix[a][a] = m->armature;
    }
    float m00 = m->yaw_izz;
    for (uint32_t i = 0u; i < 3u; ++i) {
        const float s = sinf(gm.theta[i]);
        const float c = cosf(gm.theta[i]);
        m00 += m->mass[i] * gm.radial[i] * gm.radial[i];
        m00 += m->inertia[i][0] * s * s + m->inertia[i][2] * c * c;
    }
    mass_matrix[0][0] += m00;
    for (uint32_t a = 0u; a < 3u; ++a) {
        for (uint32_t b = 0u; b < 3u; ++b) {
            float v = 0.0f;
            const uint32_t lo = (a > b) ? a : b;
            for (uint32_t i = 0u; i < 3u; ++i) {
                v += m->mass[i] * (gm.dr[i][a] * gm.dr[i][b] + gm.dh[i][a] * gm.dh[i][b]);
                if (i >= lo) {
                    v += m->inertia[i][1];
                }
            }
            mass_matrix[a + 1u][b + 1u] += v;
        }
    }

    float grad[3];
    for (uint32_t j = 0u; j < 3u; ++j) {
        float v = 0.0f;
        for (uint32_t i = 0u; i < 3u; ++i) {
            v += 2.0f * m->mass[i] * gm.radial[i] * gm.dr[i][j];
            if (i >= j) {
                v += (m->inertia[i][0] - m->inertia[i][2]) * sinf(2.0f * gm.theta[i]);
            }
        }
        grad[j] = v;
    }
    bias[0] = (grad[0] * qd[1] + grad[1] * qd[2] + grad[2] * qd[3]) * qd[0];
    float xw[3];
    float zw[3];
    for (uint32_t i = 0u; i < 3u; ++i) {
        float sx = 0.0f;
        float sz = 0.0f;
        for (uint32_t k = 0u; k < 3u; ++k) {
            const float w2 = omega[k] * omega[k];
            sx += gm.x[i][k] * w2;
            sz += gm.z[i][k] * w2;
        }
        xw[i] = sx;
        zw[i] = sz;
    }
    for (uint32_t j = 0u; j < 3u; ++j) {
        float v = 0.0f;
        for (uint32_t i = 0u; i < 3u; ++i) {
            v += gm.dr[i][j] * m->mass[i] * (-xw[i]);
            v += gm.dh[i][j] * m->mass[i] * (m->gravity - zw[i]);
        }
        bias[j + 1u] = v - grad[j] * qd[0] * qd[0] * 0.5f;
    }
}

void arm_dyn_gravity(const ArmDynModel *m, const float q[ARM_NJ], float g[ARM_NJ])
{
    ArmGeom gm;
    geom(m, q, &gm);
    g[0] = 0.0f;
    for (uint32_t j = 0u; j < 3u; ++j) {
        float v = 0.0f;
        for (uint32_t i = 0u; i < 3u; ++i) {
            v += gm.dh[i][j] * m->mass[i] * m->gravity;
        }
        g[j + 1u] = v;
    }
}

void arm_dyn_inverse(const ArmDynModel *m, const float q[ARM_NJ], const float qd[ARM_NJ],
                     const float qdd[ARM_NJ], float tau[ARM_NJ])
{
    float mm[ARM_NJ][ARM_NJ];
    float h[ARM_NJ];
    arm_dyn_terms(m, q, qd, mm, h);
    for (uint32_t a = 0u; a < ARM_NJ; ++a) {
        float v = h[a];
        for (uint32_t b = 0u; b < ARM_NJ; ++b) {
            v += mm[a][b] * qdd[b];
        }
        tau[a] = v;
    }
}

void arm_fk(const float q[ARM_NJ], float pose[ARM_NJ])
{
    float acc = 0.0f;
    float radial = 0.0f;
    float height = ARM_TAB_SHOULDER_HEIGHT;
    for (uint32_t k = 0u; k < 3u; ++k) {
        acc += q[k + 1u];
        radial += ARM_TAB_LENGTH[k] * cosf(acc);
        height += ARM_TAB_LENGTH[k] * sinf(acc);
    }
    pose[0] = radial * cosf(q[0]);
    pose[1] = radial * sinf(q[0]);
    pose[2] = height;
    pose[3] = acc;
}
