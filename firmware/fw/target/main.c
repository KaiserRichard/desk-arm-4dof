/*
 * ARM_A5 STM32H723 main loop (compile-only). 1 kHz SysTick paces arm_app_tick.
 * Order per tick (as in WBR target/main.c): drain host bytes, poll CAN,
 * assemble sensors, run the portable app, send drive frames + telemetry.
 */
#include "arm_app.h"
#include "arm_can.h"
#include "target_io.h"

#include <string.h>

static ArmApp g_app;
static volatile uint32_t g_tick;

typedef struct {
    float    q[ARM_NJ];
    float    qd[ARM_NJ];
    uint32_t stamp_ms[ARM_NJ];
    uint8_t  seen[ARM_NJ];
    uint32_t now_ms;
} JointCache;

static JointCache g_joints;

void SysTick_Handler(void)
{
    g_tick += 1u;
}

static void on_can(uint16_t id, const uint8_t *data, uint8_t len, void *ctx)
{
    JointCache *jc = (JointCache *)ctx;
    if (id == ARM_CAN_ID_HOST_TO_ARM) {
        arm_app_rx_bytes(&g_app, data, len);
        return;
    }
    if (len != DAMIAO_CAN_DLC) {
        return;
    }
    DamiaoMitFeedback fb;
    const int j = arm_can_unpack_reply(&g_app.cfg, id, data, len, &fb);
    if (j >= 0) {
        const uint32_t k = (uint32_t)j;
        jc->q[k] = fb.pos;
        jc->qd[k] = fb.vel;
        jc->stamp_ms[k] = jc->now_ms;
        jc->seen[k] = 1u;
    }
}

int main(void)
{
    ArmConfig cfg;
    arm_config_default(&cfg);
    arm_app_init(&g_app, &cfg, ARM_CTRL_PD_GRAV);
    memset(&g_joints, 0, sizeof(g_joints));
    target_systick_init_1khz();

    uint32_t last_tick = g_tick;
    for (;;) {
        while (g_tick == last_tick) {
            __asm volatile("wfi");
        }
        last_tick = g_tick;
        g_joints.now_ms += 1u;

        uint8_t buf[256];
        const size_t n = target_usb_cdc_read(buf, sizeof(buf));
        arm_app_rx_bytes(&g_app, buf, n);
        target_can_poll(on_can, &g_joints);

        ArmSensors s;
        uint8_t valid = 1u;
        for (uint32_t j = 0u; j < ARM_NJ; ++j) {
            s.q[j] = g_joints.q[j];
            s.qd[j] = g_joints.qd[j];
            if (g_joints.seen[j] == 0u ||
                (g_joints.now_ms - g_joints.stamp_ms[j]) > TARGET_JOINT_STALE_MS) {
                valid = 0u;
            }
        }
        s.meas_valid = valid;
        s.estop_open = target_estop_open();

        ArmOutputs out;
        arm_app_tick(&g_app, &s, &out);

        uint8_t frames[ARM_NJ][DAMIAO_CAN_DLC];
        if (out.torque_enable != 0u &&
            arm_can_pack_torques(&g_app.cfg, out.tau, frames) == DAMIAO_OK) {
            for (uint32_t j = 0u; j < ARM_NJ; ++j) {
                (void)target_can_send((uint16_t)(ARM_CAN_ID_JOINT_CMD_BASE + j), frames[j],
                                      (uint8_t)DAMIAO_CAN_DLC);
            }
        } else {
            uint8_t off[DAMIAO_CAN_DLC];
            damiao_pack_disable(off);
            for (uint32_t j = 0u; j < ARM_NJ; ++j) {
                (void)target_can_send((uint16_t)(ARM_CAN_ID_JOINT_CMD_BASE + j), off,
                                      (uint8_t)DAMIAO_CAN_DLC);
            }
        }

        uint8_t tx[512];
        const size_t m = arm_app_tx_take(&g_app, tx, sizeof(tx));
        if (m > 0u) {
            (void)target_usb_cdc_write(tx, m);
            uint8_t chunks[8][ARM_CANFD_MAX_DATA];
            uint8_t lens[8];
            const size_t c = arm_can_tunnel_split(tx, m, chunks, lens, 8u);
            for (size_t i = 0u; i < c; ++i) {
                (void)target_can_send((uint16_t)ARM_CAN_ID_ARM_TO_HOST, chunks[i], lens[i]);
            }
        }
    }
}
