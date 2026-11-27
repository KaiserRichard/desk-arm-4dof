/* Protocol + application integration: frames in, FSM/trajectory/torque out. */
#include "arm_app.h"
#include "arm_can.h"
#include "arm_test.h"

static ArmApp app;
static ArmSensors sens;
static uint32_t host_seq = 100;

typedef struct {
    int n_ack;
    uint32_t ack_seq;
    uint8_t ack_msg;
    uint8_t ack_code;
    float ack_dur;
    int n_status;
    ArmStatusMsg status;
} Rx;
static Rx rx;
static UsbLinkRxParser host_parser;

static size_t make_frame(uint8_t type, const uint8_t *p, uint16_t len, uint8_t *wire)
{
    UsbLinkHeader h;
    h.ver_major = USB_LINK_VER_MAJOR;
    h.ver_minor = USB_LINK_VER_MINOR;
    h.msg_type = type;
    h.flags = 0;
    h.seq = host_seq++;
    h.timestamp_us = 0;
    h.payload_len = len;
    size_t n = 0;
    CHECK(usb_link_encode(&h, p, wire, USB_LINK_MAX_WIRE_FRAME, &n) == USB_LINK_OK);
    return n;
}

static void send(uint8_t type, const uint8_t *p, uint16_t len)
{
    uint8_t wire[USB_LINK_MAX_WIRE_FRAME];
    const size_t n = make_frame(type, p, len, wire);
    arm_app_rx_bytes(&app, wire, n);
}

static void drain(void)
{
    uint8_t buf[ARM_APP_TX_BUF];
    const size_t n = arm_app_tx_take(&app, buf, sizeof(buf));
    for (size_t i = 0; i < n; ++i) {
        UsbLinkHeader h;
        uint8_t p[USB_LINK_MAX_PAYLOAD];
        if (usb_link_rx_feed(&host_parser, buf[i], &h, p, sizeof(p)) == USB_LINK_OK) {
            if (h.msg_type == ARM_MSG_ACK && h.payload_len == ARM_ACK_LEN) {
                rx.n_ack++;
                rx.ack_seq = arm_get_u32(p);
                rx.ack_msg = p[4];
                rx.ack_code = p[5];
                rx.ack_dur = arm_get_f32(&p[8]);
            } else if (h.msg_type == ARM_MSG_STATUS) {
                rx.n_status++;
                CHECK(arm_status_unpack(p, h.payload_len, &rx.status) == 0);
            }
        }
    }
}

/* Ideal plant: sensors follow the reference exactly (protocol tests only). */
static ArmOutputs tick(void)
{
    ArmOutputs o;
    arm_app_tick(&app, &sens, &o);
    if (o.torque_enable) {
        memcpy(sens.q, app.traj.ref.q, sizeof(sens.q));
        memcpy(sens.qd, app.traj.ref.qd, sizeof(sens.qd));
    }
    drain();
    return o;
}

static void setup(void)
{
    ArmConfig cfg;
    arm_config_default(&cfg);
    arm_app_init(&app, &cfg, ARM_CTRL_PD_GRAV);
    usb_link_rx_init(&host_parser);
    memset(&rx, 0, sizeof(rx));
    memset(&sens, 0, sizeof(sens));
    sens.meas_valid = 1;
    const float start[4] = {0.0f, 1.4f, -2.0f, 0.6f};
    memcpy(sens.q, start, sizeof(start));
}

static void send_arm(uint8_t action)
{
    send(ARM_MSG_CMD_ARM, &action, 1);
}

static void move_joint(const float q[4], float dur)
{
    uint8_t p[20];
    for (int j = 0; j < 4; ++j) arm_put_f32(&p[4 * j], q[j]);
    arm_put_f32(&p[16], dur);
    send(ARM_MSG_CMD_MOVE_JOINT, p, 20);
}

static void bring_to_run(void)
{
    setup();
    send_arm(ARM_ARM_ACTION_ARM);
    tick();
    CHECK(app.safety.state == ARM_ST_ARMED);
    send(ARM_MSG_CMD_HOME, NULL, 0);
    tick();
    CHECK(app.safety.state == ARM_ST_HOMING);
    for (int k = 0; k < 10000 && app.safety.state == ARM_ST_HOMING; ++k) {
        if (k % 20 == 0) send(ARM_MSG_CMD_STATUS, NULL, 0); /* heartbeat */
        tick();
    }
    CHECK(app.safety.state == ARM_ST_RUN);
}

static void t_arm_ack_and_status(void)
{
    setup();
    tick();
    CHECK(app.safety.state == ARM_ST_IDLE);
    send_arm(ARM_ARM_ACTION_ARM);
    ArmOutputs o = tick();
    CHECK(rx.n_ack == 1);
    CHECK(rx.ack_msg == ARM_MSG_CMD_ARM);
    CHECK(rx.ack_code == ARM_ACK_OK);
    CHECK(rx.ack_seq == host_seq - 1);
    CHECK(o.state == ARM_ST_ARMED);
    CHECK(o.torque_enable == 1);
    send(ARM_MSG_CMD_STATUS, NULL, 0);
    tick();
    CHECK(rx.n_status >= 1);
    CHECK(rx.status.state == ARM_ST_ARMED);
    CHECK((rx.status.flags & ARM_STATUS_FLAG_TORQUE_EN) != 0);
    CHECK_NEAR(rx.status.q[1], 1.4, 1e-6);
}

static void t_move_rejected_before_homing(void)
{
    setup();
    send_arm(ARM_ARM_ACTION_ARM);
    tick();
    const float q[4] = {0, 1.0f, -1.5f, 0.5f};
    move_joint(q, 0.5f);
    tick();
    CHECK(rx.ack_code == ARM_ACK_BAD_STATE);
    CHECK(arm_traj_idle(&app.traj) == 1);
}

static void t_home_then_moves(void)
{
    bring_to_run();
    for (int j = 0; j < 4; ++j) CHECK_NEAR(sens.q[j], app.cfg.home_q[j], 1e-5);
    const float q[4] = {0.2f, 0.9f, -1.4f, 0.5f};
    move_joint(q, 0.0f); /* fastest feasible */
    tick();
    CHECK(rx.ack_code == ARM_ACK_OK);
    CHECK(rx.ack_dur >= app.cfg.min_segment_s);
    move_joint(q, 5.0f); /* requested slower than feasible is honoured */
    tick();
    CHECK_NEAR(rx.ack_dur, 5.0, 1e-6);
}

static void t_joint_limit_nack(void)
{
    bring_to_run();
    float q[4];
    memcpy(q, app.cfg.home_q, sizeof(q));
    q[3] = 2.2f; /* beyond 2.094 rad hard range */
    move_joint(q, 0.0f);
    tick();
    CHECK(rx.ack_code == ARM_ACK_JOINT_LIMIT);
    q[3] = app.cfg.pos_max[3] + 0.01f; /* inside hard range, outside soft */
    move_joint(q, 0.0f);
    tick();
    CHECK(rx.ack_code == ARM_ACK_JOINT_LIMIT);
    CHECK(app.safety.state == ARM_ST_RUN);
    CHECK(arm_traj_idle(&app.traj) == 1);
    q[3] = NAN;
    move_joint(q, 0.0f);
    tick();
    CHECK(rx.ack_code == ARM_ACK_BAD_VALUE);
}

static void t_move_pose_check(void)
{
    bring_to_run();
    const float q[4] = {0.3f, 0.8f, -1.3f, 0.5f};
    float pose[4];
    arm_fk(q, pose);
    uint8_t p[36];
    for (int j = 0; j < 4; ++j) {
        arm_put_f32(&p[4 * j], pose[j]);
        arm_put_f32(&p[16 + 4 * j], q[j]);
    }
    arm_put_f32(&p[32], 0.0f);
    send(ARM_MSG_CMD_MOVE_POSE, p, 36);
    tick();
    CHECK(rx.ack_code == ARM_ACK_OK);
    arm_put_f32(&p[0], pose[0] + 0.01f); /* 10 mm disagreement with Pi IK */
    send(ARM_MSG_CMD_MOVE_POSE, p, 36);
    tick();
    CHECK(rx.ack_code == ARM_ACK_POSE_MISMATCH);
    send(ARM_MSG_CMD_MOVE_POSE, p, 20);
    tick();
    CHECK(rx.ack_code == ARM_ACK_BAD_LEN);
    send(0x2Fu, NULL, 0);
    tick();
    CHECK(rx.ack_code == ARM_ACK_UNKNOWN_MSG);
}

static void t_queue_full_nack(void)
{
    bring_to_run();
    const float q[4] = {0.0f, 1.0f, -1.5f, 0.5f};
    int ok = 0, full = 0;
    for (int k = 0; k < (int)ARM_TRAJ_QUEUE + 3; ++k) {
        move_joint(q, 1.0f);
        tick();
        if (rx.ack_code == ARM_ACK_OK) ok++;
        if (rx.ack_code == ARM_ACK_QUEUE_FULL) full++;
    }
    CHECK(ok >= (int)ARM_TRAJ_QUEUE);
    CHECK(full >= 1);
}

static void t_crc_error_ignored(void)
{
    setup();
    uint8_t action = ARM_ARM_ACTION_ARM;
    uint8_t wire[USB_LINK_MAX_WIRE_FRAME];
    size_t n = make_frame(ARM_MSG_CMD_ARM, &action, 1, wire);
    wire[5] ^= 0x10u; /* corrupt (non-zero byte stays non-zero) */
    if (wire[5] == 0) wire[5] = 1;
    arm_app_rx_bytes(&app, wire, n);
    tick();
    CHECK(rx.n_ack == 0);
    CHECK(app.host_seen == 0);
    CHECK(app.safety.state == ARM_ST_IDLE);
}

static void t_host_loss_via_app(void)
{
    bring_to_run();
    const float q[4] = {0.6f, 0.6f, -1.0f, 0.4f};
    move_joint(q, 1.0f);
    for (int k = 0; k < 300; ++k) tick(); /* mid-move, no heartbeat */
    /* last frame at the move; timeout 150 ms then brake */
    CHECK(app.safety.braking == 1 || app.safety.state == ARM_ST_ARMED);
    for (int k = 0; k < 2000 && app.safety.state != ARM_ST_ARMED; ++k) tick();
    CHECK(app.safety.state == ARM_ST_ARMED);
    CHECK(app.safety.reason == ARM_RSN_HOST_LOSS);
    ArmOutputs o = tick();
    CHECK(o.torque_enable == 1);
    move_joint(q, 1.0f); /* moves refused until re-homed */
    tick();
    CHECK(rx.ack_code == ARM_ACK_BAD_STATE);
}

static void t_estop_same_tick(void)
{
    bring_to_run();
    const float q[4] = {0.6f, 0.6f, -1.0f, 0.4f};
    move_joint(q, 1.0f);
    for (int k = 0; k < 100; ++k) tick();
    sens.estop_open = 1;
    ArmOutputs o = tick();
    CHECK(o.state == ARM_ST_FAULT);
    CHECK(o.torque_enable == 0);
    for (int j = 0; j < 4; ++j) CHECK(o.tau[j] == 0.0f);
    send_arm(ARM_ARM_ACTION_RESET);
    tick();
    CHECK(app.safety.state == ARM_ST_FAULT); /* e-stop still open */
    sens.estop_open = 0;
    memset(sens.qd, 0, sizeof(sens.qd));
    send_arm(ARM_ARM_ACTION_RESET);
    tick();
    CHECK(app.safety.state == ARM_ST_IDLE);
}

static void t_payload_and_mode(void)
{
    setup();
    uint8_t p[4];
    arm_put_f32(p, 0.5f);
    send(ARM_MSG_CMD_PAYLOAD, p, 4);
    tick();
    CHECK(rx.ack_code == ARM_ACK_OK);
    CHECK_NEAR(app.dyn.payload_kg, 0.5, 1e-7);
    arm_put_f32(p, 3.0f);
    send(ARM_MSG_CMD_PAYLOAD, p, 4);
    tick();
    CHECK(rx.ack_code == ARM_ACK_BAD_VALUE);
    uint8_t m = 1;
    send(ARM_MSG_CMD_CTRL_MODE, &m, 1);
    tick();
    CHECK(rx.ack_code == ARM_ACK_OK);
    CHECK(app.mode == ARM_CTRL_COMPUTED_TORQUE);
    send_arm(ARM_ARM_ACTION_ARM);
    tick();
    send(ARM_MSG_CMD_CTRL_MODE, &m, 1); /* not while torque is on */
    tick();
    CHECK(rx.ack_code == ARM_ACK_BAD_STATE);
}

static void t_can_tunnel(void)
{
    setup();
    uint8_t action = ARM_ARM_ACTION_ARM;
    uint8_t wire[USB_LINK_MAX_WIRE_FRAME];
    size_t n = make_frame(ARM_MSG_CMD_ARM, &action, 1, wire);
    uint8_t chunks[8][ARM_CANFD_MAX_DATA];
    uint8_t lens[8];
    /* a status frame is long enough to need two CAN-FD frames */
    uint8_t big[ARM_STATUS_LEN] = {0};
    uint8_t wire2[USB_LINK_MAX_WIRE_FRAME];
    size_t n2 = make_frame(ARM_MSG_CMD_STATUS, big, 0, wire2);
    size_t c = arm_can_tunnel_split(wire, n, chunks, lens, 8);
    CHECK(c == 1);
    for (size_t i = 0; i < c; ++i) arm_app_rx_bytes(&app, chunks[i], lens[i]);
    c = arm_can_tunnel_split(wire2, n2, chunks, lens, 8);
    for (size_t i = 0; i < c; ++i) arm_app_rx_bytes(&app, chunks[i], lens[i]);
    tick();
    CHECK(app.safety.state == ARM_ST_ARMED);
    /* long buffer splits into <= 64-byte pieces that reassemble exactly */
    uint8_t longbuf[200];
    for (int i = 0; i < 200; ++i) longbuf[i] = (uint8_t)(i + 1);
    c = arm_can_tunnel_split(longbuf, 200, chunks, lens, 8);
    CHECK(c == 4);
    CHECK(lens[0] == 64 && lens[3] == 8);
    CHECK(chunks[3][7] == 200);
}

static void t_damiao_torque_frames(void)
{
    ArmConfig cfg;
    arm_config_default(&cfg);
    const float tau[4] = {12.3f, -21.0f, 99.0f, -0.5f}; /* 99 clamps to 13.36 */
    uint8_t fr[4][DAMIAO_CAN_DLC];
    CHECK(arm_can_pack_torques(&cfg, tau, fr) == DAMIAO_OK);
    for (unsigned j = 0; j < 4; ++j) {
        DamiaoLimits lim;
        arm_can_joint_limits(&cfg, j, &lim);
        DamiaoMitCmd back;
        CHECK(damiao_unpack_mit_cmd(&lim, fr[j], &back) == DAMIAO_OK);
        const float expect = fminf(fmaxf(tau[j], -cfg.tau_max[j]), cfg.tau_max[j]);
        const float step = 2.0f * cfg.tau_max[j] / 4095.0f; /* 12-bit torque field */
        CHECK_NEAR(back.torque, expect, step);
        CHECK_NEAR(back.kp, 0.0, 1e-6);
        CHECK_NEAR(back.kd, 0.0, 1e-6);
    }
    DamiaoMitFeedback fb, out;
    memset(&fb, 0, sizeof(fb));
    fb.motor_id = 2;
    fb.pos = 1.234f;
    fb.vel = -2.5f;
    fb.torque = 3.0f;
    DamiaoLimits lim;
    arm_can_joint_limits(&cfg, 1, &lim);
    uint8_t f8[8];
    CHECK(damiao_pack_feedback(&lim, &fb, f8) == DAMIAO_OK);
    CHECK(arm_can_unpack_reply(&cfg, ARM_CAN_ID_JOINT_REPLY_BASE + 1, f8, 8, &out) == 1);
    CHECK_NEAR(out.pos, 1.234, 25.0 / 65535.0);
    CHECK(arm_can_unpack_reply(&cfg, 0x099, f8, 8, &out) == -1);
}

int main(int argc, char **argv)
{
    static const TestCase cases[] = {
        {"arm_ack_status", t_arm_ack_and_status},
        {"move_rejected_before_homing", t_move_rejected_before_homing},
        {"home_then_moves", t_home_then_moves},
        {"joint_limit_nack", t_joint_limit_nack},
        {"move_pose_check", t_move_pose_check},
        {"queue_full_nack", t_queue_full_nack},
        {"crc_error_ignored", t_crc_error_ignored},
        {"host_loss_via_app", t_host_loss_via_app},
        {"estop_same_tick", t_estop_same_tick},
        {"payload_and_mode", t_payload_and_mode},
        {"can_tunnel", t_can_tunnel},
        {"damiao_torque_frames", t_damiao_torque_frames},
    };
    return run_named(cases, sizeof(cases) / sizeof(cases[0]), argc, argv);
}
