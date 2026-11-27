from dataclasses import replace
import struct

import numpy as np
import pytest

import trajectory_adapter as a


NAMES, ZERO = a.JOINT_NAMES, a.ZERO
START = (-.52, 1.13, -1.74, .61)
END = (-.514, 1.13, -1.74, .61)
CONFIG = a.NativeConfig(tuple(map(tuple, a.LIMITS)), (8.,) * 4, (40.,) * 4, .8, .05)
READY = a.wire.FLAG_HOMED | a.wire.FLAG_TRAJ_IDLE | a.wire.FLAG_TORQUE_EN


def trajectory(stamp=0):
    return a.Trajectory(NAMES, (a.Knot(0, START, ZERO, ZERO),
                                a.Knot(180 * a.MS_NS, END, ZERO, ZERO)), stamp)


@pytest.fixture(scope="module")
def plan():
    result = a.assess(a.accept_reference(trajectory()), a.Geometry(), CONFIG, allow_reshape=True)
    assert result.plan is not None, result.reasons
    return result.plan


def clock(now, ros=None, seen=None):
    return a.Clock(now, (now + 5000) * a.MS_NS if ros is None else ros, now if seen is None else seen)


def status(now, q=START, speed=ZERO, ref=None, flags=READY, depth=0, native_state=a.RUN):
    return a.Status(now - 1, native_state, flags, depth, q, speed, a.wire_q(q) if ref is None else ref)


def decode(frame):
    return a.wire.decode_frame(frame[:-1])


def begin(plan, now=100):
    answer = a.step(a.State(), clock(now), submission=a.Submission(0, 1, plan), status=status(now))
    assert answer.event == "dispatch"
    return answer


def receipt(command, **kwargs):
    state = command.state
    return replace(a.Ack(state.dispatched_ms, state.command_seq, a.wire.CMD_MOVE_JOINT, 0,
                         state.plan.segments[state.index].applied_s), **kwargs)


def test_preserves_named_derivatives_and_integer_knots():
    source = trajectory()
    order = (2, 0, 3, 1)
    velocity, acceleration = (.01, .02, .03, .04), (.11, .22, .33, .44)
    knot = a.Knot(source.knots[1].ns, END, velocity, acceleration)
    reversed_knots = tuple(a.Knot(item.ns, *(tuple(values[idx] for idx in order)
                              for values in (item.q, item.v, item.a))) for item in (source.knots[0], knot))
    reference = a.accept_reference(a.Trajectory(tuple(NAMES[idx] for idx in order), reversed_knots))
    assert reference.knots[1] == knot
    np.testing.assert_array_equal(reference.sample(knot.ns), (END, velocity, acceleration))


@pytest.mark.parametrize("kind", ["nan", "names", "arity", "repeat_time", "entry_time", "accel_only", "effort", "mixed"])
def test_really_invalid_knot_inputs(kind):
    source = trajectory()
    start, end = source.knots
    if kind == "names":
        source = replace(source, names=NAMES[:-1] + (NAMES[0],))
    elif kind == "entry_time":
        start = replace(start, ns=1)
    else:
        changes = {"nan": {"q": (float("nan"), *END[1:])}, "arity": {"q": END[:-1]},
                   "repeat_time": {"ns": 0}, "accel_only": {"v": ()},
                   "effort": {"effort": ZERO}, "mixed": {"a": ()}}
        end = replace(end, **changes[kind])
    with pytest.raises(ValueError):
        a.accept_reference(replace(source, knots=(start, end)))


def test_ros_representation_and_action_tolerances():
    assert a.ros_ns(1, 7) == 1_000_000_007
    for parts in ((True, 0), (0, 10**9), (2**31, 0), (0, -1)):
        with pytest.raises(ValueError):
            a.ros_ns(*parts)
    assert a.action_limits(path=((NAMES[2], .003, 0., 0.),)).path_q[2] == .003
    for row in ((NAMES[0], -1., 0., 0.), (NAMES[0], 0., 0., .1), ("unknown", 0., 0., 0.)):
        with pytest.raises(ValueError):
            a.action_limits(path=(row,))


def test_rejects_conversion_without_authority_or_geometry():
    reference = a.accept_reference(trajectory())
    assert a.assess(reference, a.Geometry(), CONFIG).reasons == ("no_reshape_authority",)

    class Collision:
        def sample(self, joints):
            return .004, 0.

    result = a.assess(reference, Collision(), CONFIG, allow_reshape=True)
    assert result.plan is None
    assert {"native_table_clearance", "native_self_collision"} <= set(result.reasons)


def test_original_interpolated_joint_limit_not_endpoint_only():
    source = trajectory()
    original = a.accept_reference(replace(source, knots=(replace(source.knots[0], v=(80., 0., 0., 0.)),
                                                         replace(source.knots[1], v=(-80., 0., 0., 0.)))))
    result = a.assess(original, a.Geometry(), CONFIG, allow_reshape=True)
    assert result.plan is None
    assert "original_joint_limit" in result.reasons and "original_velocity_limit" in result.reasons


def test_segments_publish_motion_and_hold_timing():
    source = trajectory()
    extended = replace(source, knots=(*source.knots, a.Knot(360 * a.MS_NS, START, ZERO, ZERO)))
    result = a.assess(a.accept_reference(extended), a.Geometry(), CONFIG, allow_reshape=True)
    assert result.plan is not None, result.reasons
    assert result.metrics["native_start_ms"] == [0, 183]
    assert result.metrics["native_arrival_ns"] == [0, 180 * a.MS_NS, 363 * a.MS_NS]
    np.testing.assert_array_equal(result.plan.shaped.sample(181 * a.MS_NS)[1:], (ZERO, ZERO))


def test_dispatch_bytes_are_canonical_and_ack_does_not_complete(plan):
    dispatched = begin(plan)
    msg, sequence, stamp_us, payload = decode(dispatched.frame)
    assert (msg, sequence, stamp_us) == (a.wire.CMD_MOVE_JOINT, 1, 100_000)
    assert struct.unpack("<5f", payload) == (*a.wire_q(END), plan.segments[0].applied_s)
    answer = a.step(dispatched.state, clock(101), status=status(101), acks=(receipt(dispatched),))
    assert (answer.event, answer.state.phase, answer.frame) == ("native_accepted", "running", b"")


@pytest.mark.parametrize("kind", ["stale", "paused", "forward_jump", "backward", "host_gap", "host_invalid"])
def test_clock_fault_blocks_motion(plan, kind):
    initial = a.step(a.State(), clock(100)).state
    ticks = {"stale": clock(104, seen=100), "paused": clock(101, ros=clock(100).ros_ns),
             "forward_jump": clock(101, ros=clock(106).ros_ns), "backward": clock(101, ros=clock(99).ros_ns),
             "host_gap": clock(106), "host_invalid": a.Clock(101., 5_101_000_000, 101)}
    decision = a.step(initial, ticks[kind], submission=a.Submission(0, 1, plan))
    assert decision.frame == b"" and decision.state.phase == "hold"


@pytest.mark.parametrize("lead", [-1, 1, 101 * a.MS_NS])
def test_old_off_tick_too_future_header_rejected(plan, lead):
    future = replace(plan, original=replace(plan.original, stamp_ns=clock(100).ros_ns + lead))
    answer = a.step(a.State(), clock(100), submission=a.Submission(0, 1, future), status=status(100))
    assert answer.event == "stale_or_unrepresentable_header_stamp" and not answer.frame


def test_duplicate_and_mismatched_ack_are_not_execution(plan):
    dispatched = begin(plan)
    ignored = a.step(dispatched.state, clock(101), status=status(101),
                     acks=(receipt(dispatched, seq=2, code=2), receipt(dispatched, msg=a.wire.CMD_HOME)))
    assert ignored.event == "unmatched_ack_ignored" and ignored.state.phase == "ack"
    accepted = a.step(ignored.state, clock(102), status=status(102), acks=(receipt(dispatched),) * 2)
    duplicate = a.step(accepted.state, clock(103), status=status(103), acks=(receipt(dispatched, code=2),))
    assert duplicate.event == "nonpending_ack_ignored" and duplicate.state.phase == "running"
    assert duplicate.frame == b""


def test_late_exact_ack_does_not_release_hold(plan):
    dispatched = begin(plan)
    state = dispatched.state
    for now in range(101, 121):
        state = a.step(state, clock(now), status=status(now)).state
    late = a.step(state, clock(121), status=status(121), acks=(receipt(dispatched),))
    assert late.state.phase == "hold" and late.event == "ack_timeout"
    assert decode(late.frame)[0] == a.wire.CMD_STOP


@pytest.mark.parametrize("changed,reason", [({"code": 2}, "native_nack"),
                                            ({"duration": .181}, "unexpected_applied_duration")])
def test_matching_bad_receipt_latches(plan, changed, reason):
    dispatched = begin(plan)
    answer = a.step(dispatched.state, clock(101), status=status(101), acks=(receipt(dispatched, **changed),))
    assert answer.event == reason and answer.state.stop_required
    assert decode(answer.frame)[0] == a.wire.CMD_STOP


def test_cancel_interlock_wins_over_ack_and_goals(plan):
    dispatched = begin(plan)
    cancel = a.step(dispatched.state, clock(101), status=status(101), cancel=True, acks=(receipt(dispatched),))
    assert cancel.event == "cancel_interlock" and decode(cancel.frame)[0] == a.wire.CMD_STOP
    queued = a.step(cancel.state, clock(102), status=status(102), submission=a.Submission(0, 2, plan), poll=True)
    assert queued.event == "hold_reject_goal" and not queued.frame


def test_cancel_waiting_emits_no_frames(plan):
    future = replace(plan, original=replace(plan.original, stamp_ns=clock(110).ros_ns))
    waiting = a.step(a.State(), clock(100), status=status(100), submission=a.Submission(0, 1, future))
    answer = a.step(waiting.state, clock(101), status=status(101), cancel=True, poll=True)
    assert waiting.state.phase == "waiting" and not waiting.frame
    assert answer.state.phase == "hold" and not answer.frame


def test_preemption_stops_and_does_not_queue(plan):
    dispatched = begin(plan)
    answer = a.step(dispatched.state, clock(101), submission=a.Submission(0, 2, plan), status=status(101))
    assert answer.event == "preempt_rejected_interlock" and answer.state.plan is None
    assert decode(answer.frame)[0] == a.wire.CMD_STOP


def test_stale_and_invalid_replacements_cannot_preempt(plan):
    dispatched = begin(plan)
    stale = a.step(dispatched.state, clock(101), status=status(101), submission=a.Submission(-1, 2, plan))
    assert stale.event == "stale_goal_epoch_or_id" and stale.state.phase == "ack" and not stale.frame
    invalid = a.step(stale.state, clock(102), status=status(102), submission=a.Submission(0, 2, None))
    assert invalid.event == "invalid_or_uncertified_goal" and invalid.state.phase == "ack" and not invalid.frame


def test_fault_requires_explicit_reset_and_new_epoch(plan):
    dispatched = begin(plan)
    fault = a.step(dispatched.state, clock(101), status=status(101, native_state=a.FAULT))
    held = a.step(fault.state, clock(103), status=status(103), reset=True)
    assert held.state.phase == "hold"
    reset = a.step(held.state, clock(104), status=status(104), reset=True, recovery_confirmed=True)
    assert reset.event == "explicit_reset" and reset.state.seq == fault.state.seq
    old = a.step(reset.state, clock(105), status=status(105), submission=a.Submission(0, 2, plan))
    assert old.event == "stale_goal_epoch_or_id" and not old.frame
    fresh = a.step(old.state, clock(106), status=status(106), submission=a.Submission(1, 1, plan))
    assert fresh.event == "dispatch" and decode(fresh.frame)[1] > fault.state.seq


def test_completion_requires_time_idle_and_measured_rest(plan):
    dispatched = begin(plan)
    state = a.step(dispatched.state, clock(101), status=status(101), acks=(receipt(dispatched),)).state
    for now in range(102, 281):
        answer = a.step(state, clock(now), status=status(now, q=END))
        assert answer.event != "complete"
        state = answer.state
    moving = a.step(state, clock(281), status=status(281, q=END, flags=READY, speed=(.06, 0., 0., 0.)))
    assert moving.state.phase == "running"
    reached = a.step(moving.state, clock(282), status=status(282, q=END))
    assert reached.event == "complete" and reached.receipt_seq == dispatched.state.command_seq


def test_missed_path_tolerance_faults_before_another_dispatch(plan):
    dispatched = begin(plan)
    outside = status(101, q=(START[0] + .03, *START[1:]))
    answer = a.step(dispatched.state, clock(101), status=outside, acks=(receipt(dispatched),))
    assert answer.event == "path_tolerance_violated" and decode(answer.frame)[0] == a.wire.CMD_STOP
