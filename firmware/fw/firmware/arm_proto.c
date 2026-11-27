#include "arm_proto.h"

#include <string.h>

void arm_put_u16(uint8_t *dst, uint16_t v)
{
    dst[0] = (uint8_t)(v & 0xFFu);
    dst[1] = (uint8_t)((v >> 8u) & 0xFFu);
}

void arm_put_u32(uint8_t *dst, uint32_t v)
{
    dst[0] = (uint8_t)(v & 0xFFu);
    dst[1] = (uint8_t)((v >> 8u) & 0xFFu);
    dst[2] = (uint8_t)((v >> 16u) & 0xFFu);
    dst[3] = (uint8_t)((v >> 24u) & 0xFFu);
}

void arm_put_f32(uint8_t *dst, float v)
{
    uint32_t bits;
    memcpy(&bits, &v, sizeof(bits));
    arm_put_u32(dst, bits);
}

uint16_t arm_get_u16(const uint8_t *src)
{
    return (uint16_t)((uint16_t)src[0] | (uint16_t)((uint16_t)src[1] << 8u));
}

uint32_t arm_get_u32(const uint8_t *src)
{
    return (uint32_t)src[0] | ((uint32_t)src[1] << 8u) | ((uint32_t)src[2] << 16u) |
           ((uint32_t)src[3] << 24u);
}

float arm_get_f32(const uint8_t *src)
{
    const uint32_t bits = arm_get_u32(src);
    float v;
    memcpy(&v, &bits, sizeof(v));
    return v;
}

size_t arm_status_pack(const ArmStatusMsg *m, uint8_t *out, size_t cap)
{
    if (m == NULL || out == NULL || cap < ARM_STATUS_LEN) {
        return 0u;
    }
    out[0] = m->state;
    out[1] = m->reason;
    out[2] = m->flags;
    out[3] = m->queue_depth;
    arm_put_u32(&out[4], m->time_ms);
    arm_put_u32(&out[8], m->last_seq);
    out[12] = m->last_ack_code;
    out[13] = m->last_ack_msg;
    arm_put_u16(&out[14], m->nack_count);
    size_t o = 16u;
    for (uint32_t j = 0u; j < ARM_NJ; ++j) {
        arm_put_f32(&out[o + 4u * j], m->q[j]);
        arm_put_f32(&out[o + 16u + 4u * j], m->qd[j]);
        arm_put_f32(&out[o + 32u + 4u * j], m->tau[j]);
        arm_put_f32(&out[o + 48u + 4u * j], m->q_ref[j]);
    }
    o += 64u;
    arm_put_f32(&out[o], m->payload_kg);
    return ARM_STATUS_LEN;
}

int arm_status_unpack(const uint8_t *in, size_t len, ArmStatusMsg *m)
{
    if (in == NULL || m == NULL || len != ARM_STATUS_LEN) {
        return -1;
    }
    m->state = in[0];
    m->reason = in[1];
    m->flags = in[2];
    m->queue_depth = in[3];
    m->time_ms = arm_get_u32(&in[4]);
    m->last_seq = arm_get_u32(&in[8]);
    m->last_ack_code = in[12];
    m->last_ack_msg = in[13];
    m->nack_count = arm_get_u16(&in[14]);
    for (uint32_t j = 0u; j < ARM_NJ; ++j) {
        m->q[j] = arm_get_f32(&in[16u + 4u * j]);
        m->qd[j] = arm_get_f32(&in[32u + 4u * j]);
        m->tau[j] = arm_get_f32(&in[48u + 4u * j]);
        m->q_ref[j] = arm_get_f32(&in[64u + 4u * j]);
    }
    m->payload_kg = arm_get_f32(&in[80u]);
    return 0;
}
