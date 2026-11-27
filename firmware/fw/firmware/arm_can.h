/*
 * ARM_A5 CAN mapping (FDCAN1, single bus) [ASSUMED IDs, bench must confirm].
 *
 *  Joint drives: WBR damiao_mit.[ch] MIT frames reused unchanged, torque-only
 *    (kp = kd = 0, p = v = 0, t = tau). cmd ID 0x001..0x004, reply 0x011..0x014.
 *    Codec torque range per joint = +/- tau_max (drive TMAX must be set to match).
 *  Host tunnel: the usb_link wire bytes (COBS + 0x00 delimiter) chunked into
 *    CAN-FD data frames of <= 64 bytes, ID 0x300 host->arm, 0x301 arm->host.
 *    The receiver feeds chunks into the same usb_link stream parser, so the
 *    command protocol is identical over USB-CDC and CAN.
 */
#ifndef ARM_CAN_H
#define ARM_CAN_H

#include "arm_config.h"
#include "damiao_mit.h"

#include <stddef.h>
#include <stdint.h>

#define ARM_CAN_ID_JOINT_CMD_BASE   0x001u
#define ARM_CAN_ID_JOINT_REPLY_BASE 0x011u
#define ARM_CAN_ID_HOST_TO_ARM      0x300u
#define ARM_CAN_ID_ARM_TO_HOST      0x301u
#define ARM_CANFD_MAX_DATA          64u

/* MIT codec limits for joint j (position +/-12.5 rad, velocity +/-30 rad/s as
 * in the WBR DM4310 preset, torque +/- tau_max[j]). */
void arm_can_joint_limits(const ArmConfig *cfg, uint32_t joint, DamiaoLimits *lim);

/* Pack torque-only MIT command frames for all joints (clamped to tau_max). */
DamiaoStatus arm_can_pack_torques(const ArmConfig *cfg, const float tau[ARM_NJ],
                                  uint8_t frames[ARM_NJ][DAMIAO_CAN_DLC]);

/* Decode one drive reply; returns joint index 0..3 or -1. */
int arm_can_unpack_reply(const ArmConfig *cfg, uint16_t can_id,
                         const uint8_t data[DAMIAO_CAN_DLC], uint8_t dlc,
                         DamiaoMitFeedback *fb);

/* Split wire bytes into CAN-FD payload chunks; returns number of chunks written. */
size_t arm_can_tunnel_split(const uint8_t *wire, size_t len,
                            uint8_t chunks[][ARM_CANFD_MAX_DATA], uint8_t chunk_len[],
                            size_t max_chunks);

#endif /* ARM_CAN_H */
