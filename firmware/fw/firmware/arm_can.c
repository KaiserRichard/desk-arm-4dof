#include "arm_can.h"

#include <string.h>

void arm_can_joint_limits(const ArmConfig *cfg, uint32_t joint, DamiaoLimits *lim)
{
    *lim = damiao_limits_dm4310();
    const float t = (cfg != NULL && joint < ARM_NJ) ? cfg->tau_max[joint] : 0.0f;
    lim->t_min = -t;
    lim->t_max = t;
    lim->cmd_torque_clamp = t;
}

DamiaoStatus arm_can_pack_torques(const ArmConfig *cfg, const float tau[ARM_NJ],
                                  uint8_t frames[ARM_NJ][DAMIAO_CAN_DLC])
{
    if (cfg == NULL || tau == NULL || frames == NULL) {
        return DAMIAO_ERR_NULL_PTR;
    }
    for (uint32_t j = 0u; j < ARM_NJ; ++j) {
        DamiaoLimits lim;
        arm_can_joint_limits(cfg, j, &lim);
        DamiaoMitCmd cmd;
        cmd.pos = 0.0f;
        cmd.vel = 0.0f;
        cmd.kp = 0.0f;
        cmd.kd = 0.0f;
        cmd.torque = tau[j];
        const DamiaoStatus st = damiao_pack_mit_cmd_clamped(&lim, &cmd, frames[j]);
        if (st != DAMIAO_OK) {
            return st;
        }
    }
    return DAMIAO_OK;
}

int arm_can_unpack_reply(const ArmConfig *cfg, uint16_t can_id,
                         const uint8_t data[DAMIAO_CAN_DLC], uint8_t dlc,
                         DamiaoMitFeedback *fb)
{
    if (can_id < ARM_CAN_ID_JOINT_REPLY_BASE ||
        can_id >= ARM_CAN_ID_JOINT_REPLY_BASE + ARM_NJ) {
        return -1;
    }
    const uint32_t j = (uint32_t)can_id - ARM_CAN_ID_JOINT_REPLY_BASE;
    DamiaoLimits lim;
    arm_can_joint_limits(cfg, j, &lim);
    if (damiao_unpack_feedback(&lim, data, dlc, fb) != DAMIAO_OK) {
        return -1;
    }
    return (int)j;
}

size_t arm_can_tunnel_split(const uint8_t *wire, size_t len,
                            uint8_t chunks[][ARM_CANFD_MAX_DATA], uint8_t chunk_len[],
                            size_t max_chunks)
{
    if (wire == NULL || chunks == NULL || chunk_len == NULL) {
        return 0u;
    }
    size_t n = 0u;
    size_t off = 0u;
    while (off < len && n < max_chunks) {
        const size_t take = (len - off > ARM_CANFD_MAX_DATA) ? ARM_CANFD_MAX_DATA : (len - off);
        memcpy(chunks[n], &wire[off], take);
        chunk_len[n] = (uint8_t)take;
        off += take;
        n += 1u;
    }
    return n;
}
