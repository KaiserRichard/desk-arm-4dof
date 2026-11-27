#include "arm_traj.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define QUINTIC_VEL_PEAK 1.875f      /* max s'(u) [COMPUTED] */
#define QUINTIC_ACC_PEAK 5.77350269f /* max |s''(u)| = 10/sqrt(3) [COMPUTED] */

static float clampf(float x, float lo, float hi)
{
    return (x < lo) ? lo : ((x > hi) ? hi : x);
}

void arm_seg_sample(const ArmSegment *seg, float t_s, ArmRef *out)
{
    const float T = seg->duration_s;
    const float t = clampf(t_s, 0.0f, T);
    const float u = (T > 0.0f) ? (t / T) : 1.0f;
    const float u2 = u * u;
    const float u3 = u2 * u;
    const float u4 = u3 * u;
    const float u5 = u4 * u;
    const float s = 10.0f * u3 - 15.0f * u4 + 6.0f * u5;
    const float sd = 30.0f * u2 - 60.0f * u3 + 30.0f * u4;   /* ds/du */
    const float sdd = 60.0f * u - 180.0f * u2 + 120.0f * u3; /* d2s/du2 */
    const float invT = (T > 0.0f) ? (1.0f / T) : 0.0f;
    for (uint32_t j = 0u; j < ARM_NJ; ++j) {
        if (seg->kind == (uint8_t)ARM_SEG_BRAKE) {
            const float v0 = seg->v0[j];
            const float integral = u - 2.5f * u4 + 3.0f * u5 - u5 * u;
            out->q[j] = seg->q0[j] + v0 * T * integral;
            out->qd[j] = v0 * (1.0f - s);
            out->qdd[j] = -v0 * sd * invT;
        } else {
            const float d = seg->q1[j] - seg->q0[j];
            out->q[j] = seg->q0[j] + s * d;
            out->qd[j] = sd * d * invT;
            out->qdd[j] = sdd * d * invT * invT;
        }
    }
}

float arm_traj_min_duration(const float q0[ARM_NJ], const float q1[ARM_NJ],
                            const float vel_max[ARM_NJ], const float acc_max[ARM_NJ],
                            float fraction, float min_s)
{
    float T = min_s;
    for (uint32_t j = 0u; j < ARM_NJ; ++j) {
        const float d = fabsf(q1[j] - q0[j]);
        const float v = vel_max[j] * fraction;
        const float a = acc_max[j] * fraction;
        if (v > 0.0f) {
            const float tv = QUINTIC_VEL_PEAK * d / v;
            T = (tv > T) ? tv : T;
        }
        if (a > 0.0f) {
            const float ta = sqrtf(QUINTIC_ACC_PEAK * d / a);
            T = (ta > T) ? ta : T;
        }
    }
    /* Round up to whole control ticks. */
    return ceilf(T * 1000.0f - 1.0e-3f) / 1000.0f;
}

static void hold_ref(ArmTraj *tr, const float q[ARM_NJ])
{
    for (uint32_t j = 0u; j < ARM_NJ; ++j) {
        tr->ref.q[j] = q[j];
        tr->ref.qd[j] = 0.0f;
        tr->ref.qdd[j] = 0.0f;
    }
}

void arm_traj_reset(ArmTraj *tr, const float q[ARM_NJ])
{
    if (tr == NULL || q == NULL) {
        return;
    }
    memset(tr, 0, sizeof(*tr));
    memcpy(tr->tail, q, sizeof(tr->tail));
    hold_ref(tr, q);
}

int arm_traj_push(ArmTraj *tr, const float q1[ARM_NJ], float duration_s)
{
    if (tr == NULL || q1 == NULL || !(duration_s > 0.0f) || !isfinite(duration_s)) {
        return -1;
    }
    if (tr->count >= ARM_TRAJ_QUEUE) {
        return -1;
    }
    ArmSegment seg;
    memset(&seg, 0, sizeof(seg));
    seg.kind = (uint8_t)ARM_SEG_QUINTIC;
    memcpy(seg.q0, tr->tail, sizeof(seg.q0));
    memcpy(seg.q1, q1, sizeof(seg.q1));
    seg.duration_s = duration_s;
    const uint8_t slot = (uint8_t)((tr->head + tr->count) % ARM_TRAJ_QUEUE);
    tr->queue[slot] = seg;
    tr->count = (uint8_t)(tr->count + 1u);
    memcpy(tr->tail, q1, sizeof(tr->tail));
    return 0;
}

void arm_traj_brake(ArmTraj *tr, const float acc_max[ARM_NJ], float fraction)
{
    if (tr == NULL) {
        return;
    }
    float T = 0.02f; /* shortest stop, s [ASSUMED] */
    for (uint32_t j = 0u; j < ARM_NJ; ++j) {
        const float a = acc_max[j] * fraction;
        if (a > 0.0f) {
            const float tj = QUINTIC_VEL_PEAK * fabsf(tr->ref.qd[j]) / a;
            T = (tj > T) ? tj : T;
        }
    }
    T = ceilf(T * 1000.0f - 1.0e-3f) / 1000.0f;
    ArmSegment seg;
    memset(&seg, 0, sizeof(seg));
    seg.kind = (uint8_t)ARM_SEG_BRAKE;
    for (uint32_t j = 0u; j < ARM_NJ; ++j) {
        seg.q0[j] = tr->ref.q[j];
        seg.v0[j] = tr->ref.qd[j];
        seg.q1[j] = tr->ref.q[j] + 0.5f * tr->ref.qd[j] * T;
    }
    seg.duration_s = T;
    tr->head = 0u;
    tr->count = 0u;
    tr->cur = seg;
    tr->active = 1u;
    tr->t_s = 0.0f;
    memcpy(tr->tail, seg.q1, sizeof(tr->tail));
    arm_seg_sample(&tr->cur, 0.0f, &tr->ref);
}

static uint8_t pop(ArmTraj *tr)
{
    if (tr->count == 0u) {
        return 0u;
    }
    tr->cur = tr->queue[tr->head];
    tr->head = (uint8_t)((tr->head + 1u) % ARM_TRAJ_QUEUE);
    tr->count = (uint8_t)(tr->count - 1u);
    tr->active = 1u;
    return 1u;
}

void arm_traj_step(ArmTraj *tr, float dt_s)
{
    if (tr == NULL) {
        return;
    }
    if (tr->active == 0u) {
        if (pop(tr) == 0u) {
            hold_ref(tr, tr->tail);
            return;
        }
        /* A newly started segment begins at t = 0 on this tick. */
        tr->t_s = 0.0f;
        arm_seg_sample(&tr->cur, 0.0f, &tr->ref);
        return;
    }
    tr->t_s += dt_s;
    /* Carry overshoot into the next segment so boundaries are not held twice. */
    while (tr->active != 0u && tr->t_s >= tr->cur.duration_s - 1.0e-6f) {
        const float leftover = tr->t_s - tr->cur.duration_s;
        if (pop(tr) == 0u) {
            tr->active = 0u;
            hold_ref(tr, tr->tail);
            return;
        }
        tr->t_s = (leftover > 0.0f) ? leftover : 0.0f;
    }
    arm_seg_sample(&tr->cur, tr->t_s, &tr->ref);
}

uint8_t arm_traj_idle(const ArmTraj *tr)
{
    return (uint8_t)((tr->active == 0u && tr->count == 0u) ? 1u : 0u);
}

uint8_t arm_traj_depth(const ArmTraj *tr)
{
    return (uint8_t)(tr->count + tr->active);
}
