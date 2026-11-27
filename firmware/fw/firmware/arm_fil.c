/*
 * Host-only FIL shim: flat ctypes API around one static ArmApp instance.
 * Same role as WBR libwbr_balance_ctrl.so for tests/fil/run_fil.py.
 * Not linked into the STM32 image.
 */
#include "arm_app.h"

#include <string.h>

static ArmApp g_app;

int arm_fil_init(int ctrl_mode)
{
    ArmConfig cfg;
    arm_config_default(&cfg);
    arm_app_init(&g_app, &cfg, (ctrl_mode == 1) ? ARM_CTRL_COMPUTED_TORQUE : ARM_CTRL_PD_GRAV);
    return (int)sizeof(ArmApp);
}

void arm_fil_rx(const uint8_t *data, int len)
{
    if (len > 0) {
        arm_app_rx_bytes(&g_app, data, (size_t)len);
    }
}

int arm_fil_tick(const double q[4], const double qd[4], int meas_valid, int estop_open,
                 double tau_out[4])
{
    ArmSensors s;
    for (uint32_t j = 0u; j < ARM_NJ; ++j) {
        s.q[j] = (float)q[j];
        s.qd[j] = (float)qd[j];
    }
    s.meas_valid = (uint8_t)(meas_valid != 0);
    s.estop_open = (uint8_t)(estop_open != 0);
    ArmOutputs o;
    arm_app_tick(&g_app, &s, &o);
    for (uint32_t j = 0u; j < ARM_NJ; ++j) {
        tau_out[j] = (double)o.tau[j];
    }
    return (int)o.state;
}

int arm_fil_tx(uint8_t *dst, int cap)
{
    if (cap <= 0) {
        return 0;
    }
    return (int)arm_app_tx_take(&g_app, dst, (size_t)cap);
}

/* ref[0..3] = q_ref, [4..7] = qd_ref, [8..11] = qdd_ref */
void arm_fil_get_ref(double ref[12])
{
    for (uint32_t j = 0u; j < ARM_NJ; ++j) {
        ref[j] = (double)g_app.traj.ref.q[j];
        ref[4u + j] = (double)g_app.traj.ref.qd[j];
        ref[8u + j] = (double)g_app.traj.ref.qdd[j];
    }
}

int arm_fil_reason(void)
{
    return (int)g_app.safety.reason;
}

int arm_fil_flags(void)
{
    return (int)((g_app.safety.braking != 0u ? 1 : 0) | (g_app.safety.host_lost != 0u ? 2 : 0) |
                 (g_app.safety.homed != 0u ? 4 : 0) |
                 (arm_traj_idle(&g_app.traj) != 0u ? 8 : 0));
}

void arm_fil_tau_max(double out[4])
{
    for (uint32_t j = 0u; j < ARM_NJ; ++j) {
        out[j] = (double)g_app.cfg.tau_max[j];
    }
}

void arm_fil_soft_limits(double lo[4], double hi[4])
{
    for (uint32_t j = 0u; j < ARM_NJ; ++j) {
        lo[j] = (double)g_app.cfg.pos_min[j];
        hi[j] = (double)g_app.cfg.pos_max[j];
    }
}

void arm_fil_fk(const double q[4], double pose[4])
{
    float qf[ARM_NJ];
    float p[ARM_NJ];
    for (uint32_t j = 0u; j < ARM_NJ; ++j) {
        qf[j] = (float)q[j];
    }
    arm_fk(qf, p);
    for (uint32_t j = 0u; j < ARM_NJ; ++j) {
        pose[j] = (double)p[j];
    }
}
