#include "arm_traj.h"
#include "arm_test.h"

static ArmConfig cfg;

static void t_quintic_endpoints(void)
{
    ArmSegment s;
    memset(&s, 0, sizeof(s));
    s.kind = ARM_SEG_QUINTIC;
    const float q0[4] = {0.1f, 0.2f, -0.3f, 0.4f};
    const float q1[4] = {-0.5f, 1.0f, -1.2f, 0.0f};
    memcpy(s.q0, q0, sizeof(q0));
    memcpy(s.q1, q1, sizeof(q1));
    s.duration_s = 0.8f;
    ArmRef r;
    arm_seg_sample(&s, 0.0f, &r);
    for (unsigned j = 0; j < 4; ++j) {
        CHECK_NEAR(r.q[j], q0[j], 1e-7);
        CHECK_NEAR(r.qd[j], 0.0, 1e-7);
        CHECK_NEAR(r.qdd[j], 0.0, 1e-7);
    }
    arm_seg_sample(&s, 0.8f, &r);
    for (unsigned j = 0; j < 4; ++j) {
        CHECK_NEAR(r.q[j], q1[j], 1e-6);
        CHECK_NEAR(r.qd[j], 0.0, 1e-5);
        CHECK_NEAR(r.qdd[j], 0.0, 1e-4);
    }
    arm_seg_sample(&s, 0.4f, &r); /* midpoint: half way, peak velocity, zero accel */
    for (unsigned j = 0; j < 4; ++j) {
        CHECK_NEAR(r.q[j], 0.5f * (q0[j] + q1[j]), 1e-6);
        CHECK_NEAR(r.qd[j], 1.875 * (q1[j] - q0[j]) / 0.8, 1e-5);
        CHECK_NEAR(r.qdd[j], 0.0, 1e-4);
    }
    /* derivative consistency by finite difference */
    ArmRef a, b;
    arm_seg_sample(&s, 0.3f, &a);
    arm_seg_sample(&s, 0.3001f, &b);
    for (unsigned j = 0; j < 4; ++j) {
        CHECK_NEAR((b.q[j] - a.q[j]) / 1e-4, a.qd[j], 2e-3 + 2e-3 * fabs(a.qd[j]));
    }
}

static void t_min_duration_respects_caps(void)
{
    const float q0[4] = {-0.5f, 1.1f, -1.7f, 0.6f};
    const float q1[4] = {0.9f, 0.3f, -0.4f, -0.9f};
    const float T = arm_traj_min_duration(q0, q1, cfg.vel_max, cfg.acc_max, 0.8f, 0.05f);
    CHECK(T >= 0.05f);
    CHECK_NEAR(T * 1000.0f, roundf(T * 1000.0f), 1e-3); /* whole ticks */
    ArmSegment s;
    memset(&s, 0, sizeof(s));
    memcpy(s.q0, q0, sizeof(q0));
    memcpy(s.q1, q1, sizeof(q1));
    s.duration_s = T;
    float vpk[4] = {0}, apk[4] = {0};
    for (int k = 0; k <= 2000; ++k) {
        ArmRef r;
        arm_seg_sample(&s, T * (float)k / 2000.0f, &r);
        for (unsigned j = 0; j < 4; ++j) {
            vpk[j] = fmaxf(vpk[j], fabsf(r.qd[j]));
            apk[j] = fmaxf(apk[j], fabsf(r.qdd[j]));
        }
    }
    int binding = 0;
    for (unsigned j = 0; j < 4; ++j) {
        CHECK(vpk[j] <= 0.8f * cfg.vel_max[j] * 1.0001f);
        CHECK(apk[j] <= 0.8f * cfg.acc_max[j] * 1.0001f);
        if (vpk[j] > 0.79f * cfg.vel_max[j] || apk[j] > 0.79f * cfg.acc_max[j]) {
            binding = 1;
        }
    }
    CHECK(binding == 1); /* not needlessly slow */
    const float Tz = arm_traj_min_duration(q0, q0, cfg.vel_max, cfg.acc_max, 0.8f, 0.05f);
    CHECK_NEAR(Tz, 0.05, 1e-6);
}

static void t_queue_follow_continuity(void)
{
    ArmTraj tr;
    const float start[4] = {0.0f, 1.0f, -1.5f, 0.5f};
    const float a[4] = {0.3f, 1.2f, -1.3f, 0.2f};
    const float b[4] = {-0.2f, 0.9f, -1.0f, 0.1f};
    arm_traj_reset(&tr, start);
    CHECK(arm_traj_idle(&tr) == 1u);
    CHECK(arm_traj_push(&tr, a, 0.3f) == 0);
    CHECK(arm_traj_push(&tr, b, 0.2f) == 0);
    CHECK(arm_traj_depth(&tr) == 2u);
    float prev[4];
    memcpy(prev, start, sizeof(prev));
    int ticks = 0;
    float max_jump = 0.0f;
    while (arm_traj_idle(&tr) == 0u && ticks < 2000) {
        arm_traj_step(&tr, 0.001f);
        for (unsigned j = 0; j < 4; ++j) {
            max_jump = fmaxf(max_jump, fabsf(tr.ref.q[j] - prev[j]));
            prev[j] = tr.ref.q[j];
        }
        ticks++;
    }
    CHECK(ticks >= 500 && ticks <= 502); /* 0.3 + 0.2 s at 1 kHz */
    CHECK(max_jump < 0.01f);
    for (unsigned j = 0; j < 4; ++j) {
        CHECK_NEAR(tr.ref.q[j], b[j], 1e-5);
        CHECK_NEAR(tr.ref.qd[j], 0.0, 1e-6);
    }
    arm_traj_step(&tr, 0.001f); /* hold */
    CHECK_NEAR(tr.ref.q[0], b[0], 1e-6);
}

static void t_queue_full(void)
{
    ArmTraj tr;
    const float z[4] = {0, 0, 0, 0};
    arm_traj_reset(&tr, z);
    for (unsigned k = 0; k < ARM_TRAJ_QUEUE; ++k) {
        CHECK(arm_traj_push(&tr, z, 0.1f) == 0);
    }
    CHECK(arm_traj_push(&tr, z, 0.1f) == -1);
    CHECK(arm_traj_push(&tr, z, -1.0f) == -1);
    CHECK(arm_traj_push(&tr, z, NAN) == -1);
}

static void t_brake_profile(void)
{
    ArmTraj tr;
    const float start[4] = {0.0f, 1.0f, -1.5f, 0.5f};
    const float far[4] = {1.5f, 0.2f, -0.2f, -0.8f};
    arm_traj_reset(&tr, start);
    const float T = arm_traj_min_duration(start, far, cfg.vel_max, cfg.acc_max, 0.8f, 0.05f);
    arm_traj_push(&tr, far, T);
    const int mid = (int)(T * 500.0f);
    for (int k = 0; k < mid; ++k) {
        arm_traj_step(&tr, 0.001f);
    }
    float v0[4];
    memcpy(v0, tr.ref.qd, sizeof(v0));
    float speed = 0.0f;
    for (unsigned j = 0; j < 4; ++j) speed = fmaxf(speed, fabsf(v0[j]));
    CHECK(speed > 1.0f);
    arm_traj_brake(&tr, cfg.acc_max, 0.8f);
    CHECK(arm_traj_depth(&tr) == 1u); /* queue dropped */
    for (unsigned j = 0; j < 4; ++j) CHECK_NEAR(tr.ref.qd[j], v0[j], 1e-6); /* velocity continuous */
    float apk[4] = {0};
    float prev[4];
    memcpy(prev, tr.ref.q, sizeof(prev));
    int ticks = 0;
    while (arm_traj_idle(&tr) == 0u && ticks < 5000) {
        arm_traj_step(&tr, 0.001f);
        for (unsigned j = 0; j < 4; ++j) apk[j] = fmaxf(apk[j], fabsf(tr.ref.qdd[j]));
        ticks++;
    }
    for (unsigned j = 0; j < 4; ++j) {
        CHECK(apk[j] <= 0.8f * cfg.acc_max[j] * 1.001f);
        CHECK_NEAR(tr.ref.qd[j], 0.0, 1e-6);
        CHECK_NEAR(tr.ref.q[j], tr.tail[j], 1e-6);
    }
    CHECK(ticks < 1000); /* stop within 1 s */
}

int main(int argc, char **argv)
{
    arm_config_default(&cfg);
    static const TestCase cases[] = {
        {"quintic_endpoints", t_quintic_endpoints},
        {"min_duration_caps", t_min_duration_respects_caps},
        {"queue_continuity", t_queue_follow_continuity},
        {"queue_full", t_queue_full},
        {"brake_profile", t_brake_profile},
    };
    return run_named(cases, sizeof(cases) / sizeof(cases[0]), argc, argv);
}
