#include "arm_ctrl.h"
#include "arm_dyn.h"
#include "arm_test.h"
#include "golden_dyn.h"

static ArmConfig cfg;

static void t_dyn_vs_mujoco(void)
{
    double worst = 0.0;
    for (unsigned k = 0; k < GOLDEN_DYN_N; ++k) {
        const GoldenDyn *g = &GOLDEN_DYN[k];
        ArmDynModel m;
        arm_dyn_init(&m, g->payload, 1.0f);
        float tau[4], grav[4];
        arm_dyn_inverse(&m, g->q, g->qd, g->qdd, tau);
        arm_dyn_gravity(&m, g->q, grav);
        for (unsigned j = 0; j < 4; ++j) {
            const double tol = 2e-4 + 2e-5 * fabs(g->tau[j]);
            CHECK_NEAR(tau[j], g->tau[j], tol);
            CHECK_NEAR(grav[j], g->grav[j], 2e-4 + 2e-5 * fabs(g->grav[j]));
            worst = fmax(worst, fabs(tau[j] - g->tau[j]));
        }
    }
    printf("max |tau_C - tau_MuJoCo| = %.3g N m over %u states\n", worst, GOLDEN_DYN_N);
}

static void t_mass_matrix_spd(void)
{
    ArmDynModel m;
    arm_dyn_init(&m, 0.5f, 1.0f);
    const float q[4] = {0.3f, 0.9f, -1.4f, 0.7f};
    const float qd[4] = {0, 0, 0, 0};
    float M[4][4], h[4];
    arm_dyn_terms(&m, q, qd, M, h);
    for (unsigned a = 0; a < 4; ++a) {
        CHECK(M[a][a] > 0.0f);
        for (unsigned b = 0; b < 4; ++b) CHECK_NEAR(M[a][b], M[b][a], 1e-7);
    }
    /* leading minors positive (Sylvester) for the 3x3 pitch block */
    const double d1 = M[1][1];
    const double d2 = M[1][1] * M[2][2] - M[1][2] * M[2][1];
    CHECK(d1 > 0 && d2 > 0);
}

static void t_fk_known(void)
{
    const float z[4] = {0, 0, 0, 0};
    float p[4];
    arm_fk(z, p);
    CHECK_NEAR(p[0], 0.43, 1e-6); /* 0.19 + 0.16 + 0.08 [FROM FILE] */
    CHECK_NEAR(p[1], 0.0, 1e-7);
    CHECK_NEAR(p[2], 0.10, 1e-6);
    const float up[4] = {1.5707963f, 1.5707963f, 0, 0};
    arm_fk(up, p);
    CHECK_NEAR(p[2], 0.53, 1e-5);
    CHECK_NEAR(p[3], 1.5707963, 1e-6);
}

static ArmRef ref_at(const float q[4])
{
    ArmRef r;
    memset(&r, 0, sizeof(r));
    memcpy(r.q, q, sizeof(r.q));
    return r;
}

static void t_pd_at_reference_is_gravity(void)
{
    ArmDynModel m;
    arm_dyn_init(&m, 0.5f, 1.0f);
    const float q[4] = {-0.5f, 1.1f, -1.7f, 0.6f};
    const float qd[4] = {0, 0, 0, 0};
    ArmRef r = ref_at(q);
    ArmCtrlOut o;
    CHECK(arm_ctrl_step(ARM_CTRL_PD_GRAV, &m, &cfg, q, qd, &r, &o) == ARM_CTRL_OK);
    float g[4];
    arm_dyn_gravity(&m, q, g);
    for (unsigned j = 0; j < 4; ++j) CHECK_NEAR(o.tau[j], g[j], 1e-6);
    /* error response: Kp * e */
    r.q[1] += 0.01f;
    arm_ctrl_step(ARM_CTRL_PD_GRAV, &m, &cfg, q, qd, &r, &o);
    CHECK_NEAR(o.tau[1] - g[1], cfg.pd_kp[1] * 0.01f, 1e-4);
    CHECK(o.saturated == 0u);
}

static void t_ct_matches_inverse_dynamics(void)
{
    ArmDynModel m;
    arm_dyn_init(&m, 0.5f, 1.0f);
    const float q[4] = {0.2f, 0.8f, -1.2f, 0.4f};
    const float qd[4] = {0.5f, -0.3f, 0.7f, 0.2f};
    ArmRef r;
    memcpy(r.q, q, sizeof(r.q));
    memcpy(r.qd, qd, sizeof(r.qd));
    const float qdd[4] = {3.0f, -2.0f, 4.0f, 1.0f};
    memcpy(r.qdd, qdd, sizeof(r.qdd));
    ArmCtrlOut o;
    CHECK(arm_ctrl_step(ARM_CTRL_COMPUTED_TORQUE, &m, &cfg, q, qd, &r, &o) == ARM_CTRL_OK);
    float tau[4];
    arm_dyn_inverse(&m, q, qd, qdd, tau);
    for (unsigned j = 0; j < 4; ++j) CHECK_NEAR(o.tau[j], tau[j], 1e-5);
}

static void t_clamp_and_nonfinite(void)
{
    ArmDynModel m;
    arm_dyn_init(&m, 0.0f, 1.0f);
    const float q[4] = {0, 1.0f, -1.0f, 0};
    const float qd[4] = {0, 0, 0, 0};
    ArmRef r = ref_at(q);
    r.q[0] += 5.0f; /* huge error */
    r.q[3] -= 5.0f;
    ArmCtrlOut o;
    arm_ctrl_step(ARM_CTRL_COMPUTED_TORQUE, &m, &cfg, q, qd, &r, &o);
    CHECK_NEAR(o.tau[0], cfg.tau_max[0], 1e-6);
    CHECK_NEAR(o.tau[3], -cfg.tau_max[3], 1e-6);
    CHECK((o.saturated & 0x9u) == 0x9u);
    for (unsigned j = 0; j < 4; ++j) CHECK(fabsf(o.tau[j]) <= cfg.tau_max[j]);
    float qbad[4] = {0, NAN, 0, 0};
    CHECK(arm_ctrl_step(ARM_CTRL_PD_GRAV, &m, &cfg, qbad, qd, &r, &o) == ARM_CTRL_ERR_NONFINITE);
    for (unsigned j = 0; j < 4; ++j) CHECK(o.tau[j] == 0.0f);
    r.qdd[2] = INFINITY;
    CHECK(arm_ctrl_step(ARM_CTRL_COMPUTED_TORQUE, &m, &cfg, q, qd, &r, &o) == ARM_CTRL_ERR_NONFINITE);
}

/* Solve M x = b (4x4, partial pivot). */
static void solve4(float M[4][4], const float b[4], float x[4])
{
    double A[4][5];
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) A[i][j] = M[i][j];
        A[i][4] = b[i];
    }
    for (int c = 0; c < 4; ++c) {
        int p = c;
        for (int r = c + 1; r < 4; ++r) if (fabs(A[r][c]) > fabs(A[p][c])) p = r;
        for (int k = 0; k < 5; ++k) { double t = A[c][k]; A[c][k] = A[p][k]; A[p][k] = t; }
        for (int r = 0; r < 4; ++r) {
            if (r == c) continue;
            const double f = A[r][c] / A[c][c];
            for (int k = c; k < 5; ++k) A[r][k] -= f * A[c][k];
        }
    }
    for (int i = 0; i < 4; ++i) x[i] = (float)(A[i][4] / A[i][i]);
}

/* Closed loop on the C model (plant = same model, semi-implicit Euler at 1 kHz,
 * one-tick actuation delay): both controllers track a quintic move. */
static void closed_loop(ArmCtrlMode mode, float plant_scale, double *rms_out)
{
    ArmDynModel ctrl_m, plant_m;
    arm_dyn_init(&ctrl_m, 0.5f, 1.0f);
    arm_dyn_init(&plant_m, 0.5f, plant_scale);
    ArmTraj tr;
    const float q0[4] = {-0.5236f, 1.1345f, -1.7453f, 0.6109f};
    const float q1[4] = {0.3f, 0.7f, -1.2f, 0.5f};
    arm_traj_reset(&tr, q0);
    const float T = arm_traj_min_duration(q0, q1, cfg.vel_max, cfg.acc_max, 0.8f, 0.05f);
    arm_traj_push(&tr, q1, T);
    float q[4], qd[4] = {0, 0, 0, 0}, tau_prev[4];
    memcpy(q, q0, sizeof(q));
    arm_dyn_gravity(&plant_m, q, tau_prev);
    double se = 0.0;
    int n = 0;
    const int steps = (int)(T * 1000.0f) + 300;
    for (int k = 0; k < steps; ++k) {
        arm_traj_step(&tr, 0.001f);
        ArmCtrlOut o;
        arm_ctrl_step(mode, &ctrl_m, &cfg, q, qd, &tr.ref, &o);
        double e2 = 0.0; /* error at the sampling instant, before integrating */
        for (int j = 0; j < 4; ++j) e2 += (double)(tr.ref.q[j] - q[j]) * (tr.ref.q[j] - q[j]);
        se += e2;
        n++;
        float M[4][4], h[4], rhs[4], qdd[4];
        arm_dyn_terms(&plant_m, q, qd, M, h);
        for (int j = 0; j < 4; ++j) rhs[j] = tau_prev[j] - h[j];
        solve4(M, rhs, qdd);
        for (int j = 0; j < 4; ++j) {
            qd[j] += 0.001f * qdd[j];
            q[j] += 0.001f * qd[j];
        }
        memcpy(tau_prev, o.tau, sizeof(tau_prev));
    }
    *rms_out = sqrt(se / n);
    /* exact model: no steady-state offset; +/-20 %: gravity-model offset allowed */
    const double final_tol = (plant_scale == 1.0f) ? 1e-3 : 1e-2;
    for (int j = 0; j < 4; ++j) CHECK_NEAR(q[j], q1[j], final_tol);
}

static void t_closed_loop_tracking(void)
{
    const ArmCtrlMode modes[2] = {ARM_CTRL_PD_GRAV, ARM_CTRL_COMPUTED_TORQUE};
    const float scales[3] = {0.8f, 1.0f, 1.2f};
    for (int a = 0; a < 2; ++a) {
        for (int b = 0; b < 3; ++b) {
            double rms = 0.0;
            closed_loop(modes[a], scales[b], &rms);
            printf("closed loop mode=%d scale=%.1f joint RMS = %.3g rad\n", a, scales[b], rms);
            /* [ASSUMED] bounds: CT nominal 1 mrad, CT mismatch 10 mrad, PD 20 mrad */
            const double bound = (a == 1) ? (b == 1 ? 1e-3 : 1e-2) : 2e-2;
            CHECK(rms < bound);
        }
    }
}

int main(int argc, char **argv)
{
    arm_config_default(&cfg);
    static const TestCase cases[] = {
        {"dyn_vs_mujoco", t_dyn_vs_mujoco},
        {"mass_matrix_spd", t_mass_matrix_spd},
        {"fk_known", t_fk_known},
        {"pd_at_ref_is_gravity", t_pd_at_reference_is_gravity},
        {"ct_matches_inverse", t_ct_matches_inverse_dynamics},
        {"clamp_nonfinite", t_clamp_and_nonfinite},
        {"closed_loop_tracking", t_closed_loop_tracking},
    };
    return run_named(cases, sizeof(cases) / sizeof(cases[0]), argc, argv);
}
