#include "arm_app.h"

#include <math.h>
#include <string.h>

static uint8_t finite_vec(const float *v, uint32_t n)
{
    for (uint32_t j = 0u; j < n; ++j) {
        if (!isfinite(v[j])) {
            return 0u;
        }
    }
    return 1u;
}

static void emit(ArmApp *app, uint8_t msg_type, const uint8_t *payload, uint16_t len)
{
    UsbLinkHeader hdr;
    hdr.ver_major = (uint8_t)USB_LINK_VER_MAJOR;
    hdr.ver_minor = (uint8_t)USB_LINK_VER_MINOR;
    hdr.msg_type = msg_type;
    hdr.flags = 0u;
    hdr.seq = app->tx_seq;
    hdr.timestamp_us = (uint64_t)app->now_ms * 1000u;
    hdr.payload_len = len;
    app->tx_seq += 1u;
    uint8_t wire[USB_LINK_MAX_WIRE_FRAME];
    size_t n = 0u;
    if (usb_link_encode(&hdr, payload, wire, sizeof(wire), &n) != USB_LINK_OK) {
        app->tx_dropped += 1u;
        return;
    }
    if (app->tx_len + n > sizeof(app->tx_buf)) {
        app->tx_dropped += 1u;
        return;
    }
    memcpy(&app->tx_buf[app->tx_len], wire, n);
    app->tx_len += n;
}

static void send_ack(ArmApp *app, uint32_t seq, uint8_t msg, ArmAckCode code, float duration)
{
    uint8_t p[ARM_ACK_LEN];
    arm_put_u32(&p[0], seq);
    p[4] = msg;
    p[5] = (uint8_t)code;
    arm_put_u16(&p[6], 0u);
    arm_put_f32(&p[8], duration);
    app->last_ack_code = (uint8_t)code;
    app->last_ack_msg = msg;
    if (code != ARM_ACK_OK) {
        app->nack_count = (uint16_t)(app->nack_count + 1u);
    }
    emit(app, (uint8_t)ARM_MSG_ACK, p, (uint16_t)ARM_ACK_LEN);
}

static void send_status(ArmApp *app)
{
    ArmStatusMsg m;
    memset(&m, 0, sizeof(m));
    m.state = (uint8_t)app->safety.state;
    m.reason = (uint8_t)app->safety.reason;
    uint8_t f = 0u;
    if (app->safety.homed != 0u) { f = (uint8_t)(f | ARM_STATUS_FLAG_HOMED); }
    if (app->safety.braking != 0u) { f = (uint8_t)(f | ARM_STATUS_FLAG_BRAKING); }
    if (app->safety.host_lost != 0u) { f = (uint8_t)(f | ARM_STATUS_FLAG_HOST_LOST); }
    if (app->safety.state == ARM_ST_ARMED || app->safety.state == ARM_ST_HOMING ||
        app->safety.state == ARM_ST_RUN) {
        f = (uint8_t)(f | ARM_STATUS_FLAG_TORQUE_EN);
    }
    if (app->last_sensors.estop_open != 0u) { f = (uint8_t)(f | ARM_STATUS_FLAG_ESTOP); }
    if (app->mode == ARM_CTRL_COMPUTED_TORQUE) { f = (uint8_t)(f | ARM_STATUS_FLAG_CT_MODE); }
    if (arm_traj_idle(&app->traj) != 0u) { f = (uint8_t)(f | ARM_STATUS_FLAG_TRAJ_IDLE); }
    m.flags = f;
    m.queue_depth = arm_traj_depth(&app->traj);
    m.time_ms = app->now_ms;
    m.last_seq = app->last_seq;
    m.last_ack_code = app->last_ack_code;
    m.last_ack_msg = app->last_ack_msg;
    m.nack_count = app->nack_count;
    memcpy(m.q, app->last_sensors.q, sizeof(m.q));
    memcpy(m.qd, app->last_sensors.qd, sizeof(m.qd));
    memcpy(m.tau, app->last_tau, sizeof(m.tau));
    memcpy(m.q_ref, app->last_q_ref, sizeof(m.q_ref));
    m.payload_kg = app->dyn.payload_kg;
    uint8_t p[ARM_STATUS_LEN];
    const size_t n = arm_status_pack(&m, p, sizeof(p));
    emit(app, (uint8_t)ARM_MSG_STATUS, p, (uint16_t)n);
}

static uint8_t inside_soft(const ArmConfig *cfg, const float q[ARM_NJ])
{
    for (uint32_t j = 0u; j < ARM_NJ; ++j) {
        if (!(q[j] >= cfg->pos_min[j] && q[j] <= cfg->pos_max[j])) {
            return 0u;
        }
    }
    return 1u;
}

static ArmAckCode queue_move(ArmApp *app, const float q[ARM_NJ], float duration, float *applied)
{
    *applied = 0.0f;
    if (app->safety.state != ARM_ST_RUN || app->safety.braking != 0u) {
        return ARM_ACK_BAD_STATE;
    }
    if (finite_vec(q, ARM_NJ) == 0u || !isfinite(duration) || duration < 0.0f ||
        duration > 60.0f) {
        return ARM_ACK_BAD_VALUE;
    }
    if (inside_soft(&app->cfg, q) == 0u) {
        return ARM_ACK_JOINT_LIMIT;
    }
    const float tmin = arm_traj_min_duration(app->traj.tail, q, app->cfg.vel_max,
                                             app->cfg.acc_max, app->cfg.plan_fraction,
                                             app->cfg.min_segment_s);
    const float T = (duration > tmin) ? (ceilf(duration * 1000.0f - 1.0e-3f) / 1000.0f) : tmin;
    if (arm_traj_push(&app->traj, q, T) != 0) {
        return ARM_ACK_QUEUE_FULL;
    }
    *applied = T;
    return ARM_ACK_OK;
}

static void handle_frame(ArmApp *app, const UsbLinkHeader *hdr, const uint8_t *p)
{
    app->frames_ok += 1u;
    app->host_seen = 1u;
    app->last_host_ms = app->now_ms;
    app->last_seq = hdr->seq;
    const uint16_t len = hdr->payload_len;
    float applied = 0.0f;
    ArmAckCode code = ARM_ACK_OK;

    switch (hdr->msg_type) {
    case ARM_MSG_CMD_ARM:
        if (len != 1u) {
            code = ARM_ACK_BAD_LEN;
        } else if (p[0] == ARM_ARM_ACTION_ARM) {
            app->req_arm = 1u;
        } else if (p[0] == ARM_ARM_ACTION_DISARM) {
            app->req_disarm = 1u;
        } else if (p[0] == ARM_ARM_ACTION_RESET) {
            app->req_reset = 1u;
        } else {
            code = ARM_ACK_BAD_VALUE;
        }
        break;

    case ARM_MSG_CMD_MOVE_JOINT:
        if (len != 20u) {
            code = ARM_ACK_BAD_LEN;
        } else {
            float q[ARM_NJ];
            for (uint32_t j = 0u; j < ARM_NJ; ++j) {
                q[j] = arm_get_f32(&p[4u * j]);
            }
            code = queue_move(app, q, arm_get_f32(&p[16]), &applied);
        }
        break;

    case ARM_MSG_CMD_MOVE_POSE:
        if (len != 36u) {
            code = ARM_ACK_BAD_LEN;
        } else {
            float pose[ARM_NJ];
            float q[ARM_NJ];
            for (uint32_t j = 0u; j < ARM_NJ; ++j) {
                pose[j] = arm_get_f32(&p[4u * j]);
                q[j] = arm_get_f32(&p[16u + 4u * j]);
            }
            if (finite_vec(pose, ARM_NJ) == 0u || finite_vec(q, ARM_NJ) == 0u) {
                code = ARM_ACK_BAD_VALUE;
            } else {
                float fk[ARM_NJ];
                arm_fk(q, fk);
                const float dx = fk[0] - pose[0];
                const float dy = fk[1] - pose[1];
                const float dz = fk[2] - pose[2];
                const float dpos = sqrtf(dx * dx + dy * dy + dz * dz);
                const float dphi = fabsf(fk[3] - pose[3]);
                if (dpos > app->cfg.pose_tol_m || dphi > app->cfg.pose_tol_rad) {
                    code = ARM_ACK_POSE_MISMATCH;
                } else {
                    code = queue_move(app, q, arm_get_f32(&p[32]), &applied);
                }
            }
        }
        break;

    case ARM_MSG_CMD_STOP:
        app->req_stop = 1u;
        break;

    case ARM_MSG_CMD_HOME:
        if (app->safety.state == ARM_ST_ARMED) {
            app->req_home = 1u;
        } else if (app->safety.state == ARM_ST_RUN) {
            code = queue_move(app, app->cfg.home_q, 0.0f, &applied);
        } else {
            code = ARM_ACK_BAD_STATE;
        }
        break;

    case ARM_MSG_CMD_STATUS:
        app->status_req = 1u;
        return; /* status frame is the reply */

    case ARM_MSG_CMD_PAYLOAD:
        if (len != 4u) {
            code = ARM_ACK_BAD_LEN;
        } else {
            const float kg = arm_get_f32(p);
            if (!isfinite(kg) || kg < 0.0f || kg > app->cfg.payload_max_kg) {
                code = ARM_ACK_BAD_VALUE;
            } else {
                arm_dyn_init(&app->dyn, kg, 1.0f);
            }
        }
        break;

    case ARM_MSG_CMD_CTRL_MODE:
        if (len != 1u) {
            code = ARM_ACK_BAD_LEN;
        } else if (app->safety.state != ARM_ST_IDLE) {
            code = ARM_ACK_BAD_STATE;
        } else if (p[0] > 1u) {
            code = ARM_ACK_BAD_VALUE;
        } else {
            app->mode = (p[0] == 1u) ? ARM_CTRL_COMPUTED_TORQUE : ARM_CTRL_PD_GRAV;
        }
        break;

    default:
        code = ARM_ACK_UNKNOWN_MSG;
        break;
    }
    send_ack(app, hdr->seq, hdr->msg_type, code, applied);
}

void arm_app_init(ArmApp *app, const ArmConfig *cfg, ArmCtrlMode mode)
{
    if (app == NULL) {
        return;
    }
    memset(app, 0, sizeof(*app));
    if (cfg != NULL) {
        app->cfg = *cfg;
    } else {
        arm_config_default(&app->cfg);
    }
    app->mode = mode;
    arm_dyn_init(&app->dyn, 0.0f, 1.0f);
    arm_safety_init(&app->safety);
    const float zero[ARM_NJ] = {0.0f, 0.0f, 0.0f, 0.0f};
    arm_traj_reset(&app->traj, zero);
    usb_link_rx_init(&app->rx);
}

void arm_app_rx_bytes(ArmApp *app, const uint8_t *data, size_t len)
{
    if (app == NULL || data == NULL) {
        return;
    }
    for (size_t i = 0u; i < len; ++i) {
        if ((uint32_t)(app->rx_head - app->rx_tail) >= ARM_APP_RX_RING) {
            app->rx_dropped += 1u;
            continue;
        }
        app->rx_ring[app->rx_head % ARM_APP_RX_RING] = data[i];
        app->rx_head += 1u;
    }
}

size_t arm_app_tx_take(ArmApp *app, uint8_t *dst, size_t cap)
{
    if (app == NULL || dst == NULL) {
        return 0u;
    }
    const size_t n = (app->tx_len < cap) ? app->tx_len : cap;
    memcpy(dst, app->tx_buf, n);
    memmove(app->tx_buf, &app->tx_buf[n], app->tx_len - n);
    app->tx_len -= n;
    return n;
}

void arm_app_tick(ArmApp *app, const ArmSensors *sens, ArmOutputs *out)
{
    if (app == NULL || sens == NULL || out == NULL) {
        return;
    }
    memset(out, 0, sizeof(*out));

    /* 1. Host bytes -> commands. */
    while (app->rx_tail != app->rx_head) {
        const uint8_t b = app->rx_ring[app->rx_tail % ARM_APP_RX_RING];
        app->rx_tail += 1u;
        UsbLinkHeader hdr;
        uint8_t payload[USB_LINK_MAX_PAYLOAD];
        if (usb_link_rx_feed(&app->rx, b, &hdr, payload, sizeof(payload)) == USB_LINK_OK) {
            handle_frame(app, &hdr, payload);
        }
    }
    app->last_sensors = *sens;

    /* 2. Safety supervisor. */
    ArmSafetyIn in;
    memset(&in, 0, sizeof(in));
    in.estop_open = sens->estop_open;
    in.meas_valid = sens->meas_valid;
    memcpy(in.q, sens->q, sizeof(in.q));
    memcpy(in.qd, sens->qd, sizeof(in.qd));
    memcpy(in.q_ref, app->last_q_ref, sizeof(in.q_ref));
    in.host_seen = app->host_seen;
    in.host_age_ms = app->now_ms - app->last_host_ms;
    in.ctrl_nonfinite = app->ctrl_nonfinite;
    in.sat_ms = app->sat_ms;
    in.traj_idle = arm_traj_idle(&app->traj);
    in.req_arm = app->req_arm;
    in.req_disarm = app->req_disarm;
    in.req_home = app->req_home;
    in.req_stop = app->req_stop;
    in.req_reset = app->req_reset;
    app->req_arm = 0u;
    app->req_disarm = 0u;
    app->req_home = 0u;
    app->req_stop = 0u;
    app->req_reset = 0u;

    ArmSafetyActions act;
    arm_safety_step(&app->safety, &app->cfg, &in, &act);

    const uint8_t q_ok = (uint8_t)(finite_vec(sens->q, ARM_NJ) & finite_vec(sens->qd, ARM_NJ));
    if ((act.capture_hold != 0u || app->safety.state == ARM_ST_FAULT) && q_ok != 0u) {
        arm_traj_reset(&app->traj, sens->q);
    }
    if (act.start_homing != 0u) {
        float hold[ARM_NJ];
        memcpy(hold, app->traj.ref.q, sizeof(hold));
        arm_traj_reset(&app->traj, hold);
        const float T = arm_traj_min_duration(hold, app->cfg.home_q, app->cfg.vel_max,
                                              app->cfg.acc_max, app->cfg.homing_fraction,
                                              app->cfg.min_segment_s);
        (void)arm_traj_push(&app->traj, app->cfg.home_q, T);
    }
    if (act.start_brake != 0u) {
        arm_traj_brake(&app->traj, app->cfg.acc_max, app->cfg.brake_fraction);
    }

    /* 3. Trajectory + control. */
    float tau[ARM_NJ] = {0.0f, 0.0f, 0.0f, 0.0f};
    if (act.torque_enable != 0u) {
        arm_traj_step(&app->traj, ARM_DT_S);
        ArmCtrlOut co;
        const ArmCtrlStatus st = arm_ctrl_step(app->mode, &app->dyn, &app->cfg, sens->q,
                                               sens->qd, &app->traj.ref, &co);
        if (st == ARM_CTRL_OK) {
            memcpy(tau, co.tau, sizeof(tau));
            app->ctrl_nonfinite = 0u;
            app->sat_ms = (co.saturated != 0u) ? (app->sat_ms + 1u) : 0u;
        } else {
            app->ctrl_nonfinite = 1u;
        }
    } else {
        app->ctrl_nonfinite = 0u;
        app->sat_ms = 0u;
    }

    /* 4. Output guard (defence in depth: finite and within the clamp). */
    for (uint32_t j = 0u; j < ARM_NJ; ++j) {
        const float lim = app->cfg.tau_max[j];
        if (act.torque_enable == 0u || !isfinite(tau[j])) {
            tau[j] = 0.0f;
        } else if (tau[j] > lim) {
            tau[j] = lim;
        } else if (tau[j] < -lim) {
            tau[j] = -lim;
        }
        out->tau[j] = tau[j];
    }
    out->torque_enable = act.torque_enable;
    out->state = (uint8_t)app->safety.state;
    out->reason = (uint8_t)app->safety.reason;
    memcpy(app->last_tau, tau, sizeof(app->last_tau));
    memcpy(app->last_q_ref, app->traj.ref.q, sizeof(app->last_q_ref));

    /* 5. Telemetry. */
    if (app->status_req != 0u ||
        (app->cfg.status_period_ms > 0u && (app->now_ms % app->cfg.status_period_ms) == 0u)) {
        send_status(app);
        app->status_req = 0u;
    }
    app->now_ms += ARM_DT_MS;
}
