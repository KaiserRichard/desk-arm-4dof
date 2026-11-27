/*
 * ARM_A5 host command protocol.
 *
 * Transport: unchanged WBR usb_link framing (18-byte header, CRC-32C, COBS,
 * 0x00 delimiter; usb_link.[ch] copied byte-identical). The same wire bytes are
 * tunnelled over CAN-FD (arm_can.h). Message ids 0x20..0x2F (host->arm) and
 * 0xA0..0xAF (arm->host) do not collide with WBR ids (0x01..0x05, 0x81..0x85).
 * All multi-byte fields little-endian; floats IEEE-754 binary32.
 *
 *  0x21 CMD_ARM        u8 action (0 disarm, 1 arm, 2 fault reset)            1 B
 *  0x22 CMD_MOVE_JOINT f32 q[4], f32 duration_s (0 = fastest feasible)       20 B
 *  0x23 CMD_MOVE_POSE  f32 pose[4] (x,y,z,pitch), f32 q[4] (Pi IK), f32 dur  36 B
 *  0x24 CMD_STOP       -                                                     0 B
 *  0x25 CMD_HOME       -                                                     0 B
 *  0x26 CMD_STATUS     - (status request; also serves as heartbeat)          0 B
 *  0x27 CMD_PAYLOAD    f32 payload_kg                                        4 B
 *  0x28 CMD_CTRL_MODE  u8 mode (0 PD+gravity, 1 computed torque)             1 B
 *  0xA1 STATUS         see ArmStatusMsg                                      ARM_STATUS_LEN
 *  0xA2 ACK            u32 seq, u8 msg_type, u8 code, u16 rsv, f32 duration  12 B
 * Any frame that decodes (CRC ok) refreshes the host-loss timer.
 */
#ifndef ARM_PROTO_H
#define ARM_PROTO_H

#include "arm_config.h"

#include <stddef.h>
#include <stdint.h>

typedef enum {
    ARM_MSG_CMD_ARM = 0x21u,
    ARM_MSG_CMD_MOVE_JOINT = 0x22u,
    ARM_MSG_CMD_MOVE_POSE = 0x23u,
    ARM_MSG_CMD_STOP = 0x24u,
    ARM_MSG_CMD_HOME = 0x25u,
    ARM_MSG_CMD_STATUS = 0x26u,
    ARM_MSG_CMD_PAYLOAD = 0x27u,
    ARM_MSG_CMD_CTRL_MODE = 0x28u,
    ARM_MSG_STATUS = 0xA1u,
    ARM_MSG_ACK = 0xA2u
} ArmMsgType;

typedef enum {
    ARM_ACK_OK = 0u,
    ARM_ACK_BAD_LEN = 1u,
    ARM_ACK_BAD_STATE = 2u,
    ARM_ACK_JOINT_LIMIT = 3u,
    ARM_ACK_POSE_MISMATCH = 4u,
    ARM_ACK_QUEUE_FULL = 5u,
    ARM_ACK_BAD_VALUE = 6u,
    ARM_ACK_UNKNOWN_MSG = 7u
} ArmAckCode;

#define ARM_ARM_ACTION_DISARM 0u
#define ARM_ARM_ACTION_ARM    1u
#define ARM_ARM_ACTION_RESET  2u

#define ARM_STATUS_FLAG_HOMED     (1u << 0u)
#define ARM_STATUS_FLAG_BRAKING   (1u << 1u)
#define ARM_STATUS_FLAG_HOST_LOST (1u << 2u)
#define ARM_STATUS_FLAG_TORQUE_EN (1u << 3u)
#define ARM_STATUS_FLAG_ESTOP     (1u << 4u)
#define ARM_STATUS_FLAG_CT_MODE   (1u << 5u)
#define ARM_STATUS_FLAG_TRAJ_IDLE (1u << 6u)

typedef struct {
    uint8_t  state;
    uint8_t  reason;
    uint8_t  flags;
    uint8_t  queue_depth;
    uint32_t time_ms;
    uint32_t last_seq;
    uint8_t  last_ack_code;
    uint8_t  last_ack_msg;
    uint16_t nack_count;
    float    q[ARM_NJ];
    float    qd[ARM_NJ];
    float    tau[ARM_NJ];
    float    q_ref[ARM_NJ];
    float    payload_kg;
} ArmStatusMsg;

#define ARM_STATUS_LEN (16u + 16u * ARM_NJ + 4u)
#define ARM_ACK_LEN 12u

void     arm_put_u16(uint8_t *dst, uint16_t v);
void     arm_put_u32(uint8_t *dst, uint32_t v);
void     arm_put_f32(uint8_t *dst, float v);
uint16_t arm_get_u16(const uint8_t *src);
uint32_t arm_get_u32(const uint8_t *src);
float    arm_get_f32(const uint8_t *src);

size_t arm_status_pack(const ArmStatusMsg *m, uint8_t *out, size_t cap);
int    arm_status_unpack(const uint8_t *in, size_t len, ArmStatusMsg *m);

#endif /* ARM_PROTO_H */
