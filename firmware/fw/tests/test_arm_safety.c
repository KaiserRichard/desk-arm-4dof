#include "arm_safety.h"
#include "arm_test.h"

static ArmConfig cfg;

static ArmSafetyIn base_in(void)
{
    ArmSafetyIn in;
    memset(&in, 0, sizeof(in));
    in.meas_valid = 1u;
    in.host_seen = 1u;
    in.host_age_ms = 5u;
    in.traj_idle = 1u;
    for (unsigned j = 0; j < ARM_NJ; ++j) {
        in.q[j] = cfg.home_q[j];
        in.q_ref[j] = cfg.home_q[j];
    }
    return in;
}

static ArmSafetyActions step(ArmSafety *s, const ArmSafetyIn *in)
{
    ArmSafetyActions a;
    arm_safety_step(s, &cfg, in, &a);
    return a;
}

static void to_run(ArmSafety *s)
{
    arm_safety_init(s);
    ArmSafetyIn in = base_in();
    in.req_arm = 1u;
    step(s, &in);
    in.req_arm = 0u;
    in.req_home = 1u;
    ArmSafetyActions a = step(s, &in);
    CHECK(a.start_homing == 1u);
    in.req_home = 0u;
    step(s, &in); /* at home, idle, at rest -> RUN */
    CHECK(s->state == ARM_ST_RUN);
}

static void t_power_on_idle(void)
{
    ArmSafety s;
    arm_safety_init(&s);
    CHECK(s.state == ARM_ST_IDLE);
    ArmSafetyIn in = base_in();
    ArmSafetyActions a = step(&s, &in);
    CHECK(a.torque_enable == 0u);
    CHECK(a.capture_hold == 1u);
    CHECK(s.state == ARM_ST_IDLE);
}

static void t_arm_gating(void)
{
    ArmSafety s;
    arm_safety_init(&s);
    ArmSafetyIn in = base_in();
    in.req_arm = 1u;
    in.host_seen = 0u; /* no host yet */
    step(&s, &in);
    CHECK(s.state == ARM_ST_IDLE);
    in.host_seen = 1u;
    in.host_age_ms = cfg.host_timeout_ms + 1u; /* stale host */
    step(&s, &in);
    CHECK(s.state == ARM_ST_IDLE);
    in.host_age_ms = 1u;
    in.q[2] = cfg.pos_max[2] + 0.01f; /* outside soft limit */
    step(&s, &in);
    CHECK(s.state == ARM_ST_IDLE);
    in.q[2] = cfg.home_q[2];
    in.meas_valid = 0u;
    step(&s, &in);
    CHECK(s.state == ARM_ST_IDLE);
    in.meas_valid = 1u;
    ArmSafetyActions a = step(&s, &in);
    CHECK(s.state == ARM_ST_ARMED);
    CHECK(s.reason == ARM_RSN_ARM_CMD);
    CHECK(a.torque_enable == 1u);
    CHECK(a.accept_moves == 0u);
}

static void t_homing_to_run(void)
{
    ArmSafety s;
    arm_safety_init(&s);
    ArmSafetyIn in = base_in();
    in.req_arm = 1u;
    step(&s, &in);
    in.req_arm = 0u;
    in.req_home = 1u;
    in.q[1] = cfg.home_q[1] + 0.5f; /* start away from home */
    in.q_ref[1] = in.q[1];
    step(&s, &in);
    CHECK(s.state == ARM_ST_HOMING);
    in.req_home = 0u;
    in.traj_idle = 0u;
    ArmSafetyActions a = step(&s, &in);
    CHECK(s.state == ARM_ST_HOMING);
    CHECK(a.accept_moves == 0u);
    in.traj_idle = 1u; /* trajectory done but not at home yet */
    step(&s, &in);
    CHECK(s.state == ARM_ST_HOMING);
    in.q[1] = cfg.home_q[1] + 0.005f;
    in.q_ref[1] = cfg.home_q[1];
    a = step(&s, &in);
    CHECK(s.state == ARM_ST_RUN);
    CHECK(s.reason == ARM_RSN_HOMED);
    CHECK(s.homed == 1u);
    CHECK(a.accept_moves == 1u);
}

static void t_estop_any_state(void)
{
    const ArmState starts[3] = {ARM_ST_IDLE, ARM_ST_ARMED, ARM_ST_RUN};
    for (unsigned k = 0; k < 3; ++k) {
        ArmSafety s;
        to_run(&s);
        s.state = starts[k];
        ArmSafetyIn in = base_in();
        in.estop_open = 1u;
        ArmSafetyActions a = step(&s, &in);
        CHECK(s.state == ARM_ST_FAULT);
        CHECK(s.reason == ARM_RSN_ESTOP);
        CHECK(a.torque_enable == 0u);
        CHECK(s.homed == 0u);
    }
}

static void t_joint_limit_fault(void)
{
    ArmSafety s;
    to_run(&s);
    ArmSafetyIn in = base_in();
    in.q[3] = cfg.pos_max[3] + 1e-3f;
    in.q_ref[3] = in.q[3];
    ArmSafetyActions a = step(&s, &in);
    CHECK(s.state == ARM_ST_FAULT);
    CHECK(s.reason == ARM_RSN_JOINT_LIMIT);
    CHECK(a.torque_enable == 0u);
    in = base_in();
    in.q[1] = cfg.pos_min[1] - 1e-3f;
    in.q_ref[1] = in.q[1];
    to_run(&s);
    step(&s, &in);
    CHECK(s.reason == ARM_RSN_JOINT_LIMIT);
}

static void t_velocity_fault(void)
{
    ArmSafety s;
    to_run(&s);
    ArmSafetyIn in = base_in();
    in.qd[1] = cfg.vel_max[1] * 1.01f;
    step(&s, &in);
    CHECK(s.state == ARM_ST_FAULT);
    CHECK(s.reason == ARM_RSN_VEL_LIMIT);
}

static void t_tracking_and_saturation(void)
{
    ArmSafety s;
    to_run(&s);
    ArmSafetyIn in = base_in();
    in.q_ref[2] = in.q[2] + cfg.track_err_max_rad * 1.1f;
    step(&s, &in);
    CHECK(s.reason == ARM_RSN_TRACKING);
    to_run(&s);
    in = base_in();
    in.sat_ms = cfg.sat_fault_ms - 1u;
    step(&s, &in);
    CHECK(s.state == ARM_ST_RUN);
    in.sat_ms = cfg.sat_fault_ms;
    step(&s, &in);
    CHECK(s.reason == ARM_RSN_TORQUE_SAT);
    to_run(&s);
    in = base_in();
    in.ctrl_nonfinite = 1u;
    step(&s, &in);
    CHECK(s.reason == ARM_RSN_NONFINITE);
    to_run(&s);
    in = base_in();
    in.q[0] = NAN;
    step(&s, &in);
    CHECK(s.reason == ARM_RSN_SENSOR_INVALID);
}

static void t_host_loss_brake(void)
{
    ArmSafety s;
    to_run(&s);
    ArmSafetyIn in = base_in();
    in.traj_idle = 0u;
    in.host_age_ms = cfg.host_timeout_ms; /* boundary: still fresh */
    ArmSafetyActions a = step(&s, &in);
    CHECK(a.start_brake == 0u);
    in.host_age_ms = cfg.host_timeout_ms + 1u;
    a = step(&s, &in);
    CHECK(a.start_brake == 1u);
    CHECK(s.braking == 1u);
    CHECK(s.host_lost == 1u);
    CHECK(a.torque_enable == 1u); /* controlled stop keeps torque */
    CHECK(a.accept_moves == 0u);
    a = step(&s, &in);
    CHECK(a.start_brake == 0u); /* brake planned once */
    in.traj_idle = 1u;
    a = step(&s, &in);
    CHECK(s.state == ARM_ST_ARMED);
    CHECK(s.reason == ARM_RSN_HOST_LOSS);
    CHECK(a.torque_enable == 1u); /* holding with gravity compensation */
    /* host loss in ARMED keeps holding */
    a = step(&s, &in);
    CHECK(s.state == ARM_ST_ARMED);
    CHECK(a.torque_enable == 1u);
    /* re-home needs a fresh host */
    in.req_home = 1u;
    step(&s, &in);
    CHECK(s.state == ARM_ST_ARMED);
    in.host_age_ms = 1u;
    step(&s, &in);
    CHECK(s.state == ARM_ST_HOMING);
}

static void t_host_loss_during_homing(void)
{
    ArmSafety s;
    arm_safety_init(&s);
    ArmSafetyIn in = base_in();
    in.req_arm = 1u;
    step(&s, &in);
    in.req_arm = 0u;
    in.req_home = 1u;
    step(&s, &in);
    in.req_home = 0u;
    in.traj_idle = 0u;
    in.host_age_ms = cfg.host_timeout_ms + 10u;
    ArmSafetyActions a = step(&s, &in);
    CHECK(s.state == ARM_ST_HOMING);
    CHECK(a.start_brake == 1u);
    in.traj_idle = 1u;
    step(&s, &in);
    CHECK(s.state == ARM_ST_ARMED);
    CHECK(s.reason == ARM_RSN_HOST_LOSS);
}

static void t_stop_cmd(void)
{
    ArmSafety s;
    to_run(&s);
    ArmSafetyIn in = base_in();
    in.traj_idle = 0u;
    in.req_stop = 1u;
    ArmSafetyActions a = step(&s, &in);
    CHECK(a.start_brake == 1u);
    CHECK(s.state == ARM_ST_RUN);
    CHECK(s.braking == 0u); /* voluntary stop: moves accepted after */
}

static void t_fault_latch_and_reset(void)
{
    ArmSafety s;
    to_run(&s);
    ArmSafetyIn in = base_in();
    in.estop_open = 1u;
    step(&s, &in);
    CHECK(s.state == ARM_ST_FAULT);
    in.req_reset = 1u; /* e-stop still open */
    step(&s, &in);
    CHECK(s.state == ARM_ST_FAULT);
    in.estop_open = 0u;
    in.req_reset = 0u;
    in.req_arm = 1u; /* arm does not clear a latched fault */
    step(&s, &in);
    CHECK(s.state == ARM_ST_FAULT);
    in.req_arm = 0u;
    in.req_reset = 1u;
    in.qd[1] = cfg.rest_vel_rad_s * 2.0f; /* still moving */
    step(&s, &in);
    CHECK(s.state == ARM_ST_FAULT);
    in.qd[1] = 0.0f;
    in.q[2] = cfg.pos_max[2] + 0.04f; /* resting on hard stop: reset still allowed */
    ArmSafetyActions a = step(&s, &in);
    CHECK(s.state == ARM_ST_IDLE);
    CHECK(s.reason == ARM_RSN_RESET);
    CHECK(a.torque_enable == 0u);
    in.req_reset = 0u;
    in.req_arm = 1u; /* outside soft limit: cannot arm */
    step(&s, &in);
    CHECK(s.state == ARM_ST_IDLE);
}

static void t_disarm_needs_rest(void)
{
    ArmSafety s;
    to_run(&s);
    ArmSafetyIn in = base_in();
    in.req_disarm = 1u;
    in.traj_idle = 0u;
    step(&s, &in);
    CHECK(s.state == ARM_ST_RUN);
    in.traj_idle = 1u;
    in.qd[0] = 1.0f;
    step(&s, &in);
    CHECK(s.state == ARM_ST_RUN);
    in.qd[0] = 0.0f;
    ArmSafetyActions a = step(&s, &in);
    CHECK(s.state == ARM_ST_IDLE);
    CHECK(a.torque_enable == 0u);
}

int main(int argc, char **argv)
{
    arm_config_default(&cfg);
    static const TestCase cases[] = {
        {"power_on_idle", t_power_on_idle},
        {"arm_gating", t_arm_gating},
        {"homing_to_run", t_homing_to_run},
        {"estop_any_state", t_estop_any_state},
        {"joint_limit_fault", t_joint_limit_fault},
        {"velocity_fault", t_velocity_fault},
        {"tracking_saturation_nonfinite", t_tracking_and_saturation},
        {"host_loss_brake", t_host_loss_brake},
        {"host_loss_during_homing", t_host_loss_during_homing},
        {"stop_cmd", t_stop_cmd},
        {"fault_latch_reset", t_fault_latch_and_reset},
        {"disarm_needs_rest", t_disarm_needs_rest},
    };
    return run_named(cases, sizeof(cases) / sizeof(cases[0]), argc, argv);
}
