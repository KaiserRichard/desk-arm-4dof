from dataclasses import replace

import pytest

from arm4_perception import payload_interlock as interlock
from arm4_perception.payload_interlock import (Assignment, Edge, Load, Memory, Operator, Phase, Receipt,
                                               Reconciliation, Sample, Slot, Status, step)


POSE = (.1, .2, -.3, .4)


def sample(tick, **updates):
    return replace(Sample(tick, POSE, 0.), **updates)


def pick():
    idle = step(Memory(), sample(0, operator=Operator.ARM))
    return step(idle.memory, sample(1, operator=Operator.START)).memory


def dwell(memory, slot, start=100):
    for tick in range(start, start + interlock.DWELL_TICKS):
        memory = step(memory, sample(tick, slot=slot, stationary_reference=True)).memory
    return memory


def request(load=Load.HEAVY, age=0):
    memory = dwell(pick(), Slot.ATTACH_DWELL)
    return step(memory, sample(150, slot=Slot.ATTACH_DWELL, stationary_reference=True,
                               trigger=True, assignment=Assignment(load, 150 - age)))


def ack(decision, tick=151, commit=151, **updates):
    receipt = Receipt(decision.request, commit, Status.COMMITTED)
    inputs = sample(tick, slot=Slot.ATTACH_DWELL, stationary_reference=True, receipt=receipt)
    return step(decision.memory, replace(inputs, **updates))


def test_start_requires_separate_arm_and_start():
    assert step(Memory(), sample(0, operator=Operator.START)).memory.phase is Phase.IDLE
    assert pick().phase is Phase.PICK


@pytest.mark.parametrize("load", [False, True, "heavy", .5, [], Load.UNLOADED, None])
def test_malformed_or_unloaded_class_does_not_issue(load):
    outcome = request(load)
    assert outcome.request is None and outcome.abort and not outcome.memory.uncertain


@pytest.mark.parametrize("age,issued", [(0, True), (100, True), (101, False), (-1, False)])
def test_assignment_age_boundaries(age, issued):
    assert bool(request(age=age).request) is issued


def test_full_contiguous_stationary_dwell_required():
    memory = dwell(pick(), Slot.ATTACH_DWELL)
    early = sample(150, slot=Slot.ATTACH_DWELL, stationary_reference=True, trigger=True,
                   assignment=Assignment(Load.LIGHT, 150))
    assert step(memory, early).request is not None
    assert step(memory, replace(early, speed=.02001)).abort
    assert step(memory, replace(early, tick=151)).abort


def test_missing_request_never_lifts():
    refused = step(pick(), sample(150, slot=Slot.CARRY))
    assert refused.abort and not refused.motion and refused.memory.confirmed is Load.UNLOADED


def test_pending_reference_cannot_advance():
    decision = request()
    assert decision.memory.phase is Phase.WAIT_ATTACH and not decision.motion
    outcome = step(decision.memory, sample(151, slot=Slot.CARRY))
    assert outcome.abort and outcome.memory.uncertain


@pytest.mark.parametrize("tick,commit,accepted", [(151, 151, True), (250, 151, True), (250, 250, True),
                                                    (251, 151, False), (151, 152, False), (151, 150, False)])
def test_receipt_time_boundaries(tick, commit, accepted):
    result = ack(request(), tick=tick, commit=commit)
    assert bool(result.load_edge) is accepted
    assert result.memory.uncertain is not accepted
    assert not result.motion


def test_wait_timeout_inclusive_after_receipt_priority():
    decision = request()
    waiting = sample(249, slot=Slot.ATTACH_DWELL, stationary_reference=True)
    assert step(decision.memory, waiting).memory.phase is Phase.WAIT_ATTACH
    timed_out = step(decision.memory, replace(waiting, tick=250))
    assert timed_out.abort and timed_out.memory.uncertain
    late = step(timed_out.memory, replace(waiting, tick=251, receipt=Receipt(decision.request, 151, Status.COMMITTED)))
    assert not late.motion and late.memory.confirmed is Load.UNLOADED and late.memory.uncertain


def test_simultaneous_fault_wins_and_latches_measured_pose():
    decision = request()
    measured = (-.2, .9, -.5, .1)
    result = ack(decision, fault="fault", q=measured)
    assert result.abort and result.memory.hold_q == measured and result.memory.uncertain
    assert result.load_edge is None and result.memory.confirmed is Load.UNLOADED
    assert step(result.memory, sample(152, q=POSE)).memory.hold_q == measured


def test_duplicate_after_commit_is_idempotent():
    decision = request()
    carry = ack(decision)
    result = step(carry.memory, sample(152, slot=Slot.CARRY, receipt=carry.memory.last))
    assert result.duplicate and result.motion and result.load_edge is None
    assert result.memory.confirmed is Load.HEAVY


@pytest.mark.parametrize("patch", [{"seq": 2}, {"seq": True}, {"edge": Edge.RELEASE}, {"load": Load.LIGHT}, {"tick": 149}])
def test_receipt_must_match_entire_request(patch):
    decision = request()
    fake = Receipt(replace(decision.request, **patch), 151, Status.COMMITTED)
    assert ack(decision, receipt=fake).abort


def test_negative_receipt_preserves_known_load():
    decision = request()
    rejected = ack(decision, receipt=Receipt(decision.request, 151, Status.NOT_COMMITTED))
    assert rejected.abort and not rejected.memory.uncertain and rejected.memory.confirmed is Load.UNLOADED


def test_contradiction_after_commit_preserves_confirmed_load_and_marks_unknown():
    decision = request()
    carry = ack(decision)
    result = step(carry.memory, sample(152, slot=Slot.CARRY,
                                     receipt=replace(carry.memory.last, status=Status.NOT_COMMITTED)))
    assert result.abort and result.memory.uncertain and result.memory.confirmed is Load.HEAVY


def test_release_and_retreat_are_gated_and_old_attach_is_reordered():
    attached = ack(request())
    assert step(attached.memory, sample(152, slot=Slot.RETREAT)).abort
    memory = dwell(attached.memory, Slot.RELEASE_DWELL, start=200)
    decision = step(memory, sample(250, slot=Slot.RELEASE_DWELL, stationary_reference=True, trigger=True))
    assert decision.request.load is Load.UNLOADED and decision.request.seq == 2
    assert step(decision.memory, sample(251, slot=Slot.RELEASE_DWELL, stationary_reference=True,
                                        receipt=attached.memory.last)).abort
    released = step(decision.memory, sample(251, slot=Slot.RELEASE_DWELL, stationary_reference=True,
                                            receipt=Receipt(decision.request, 251, Status.COMMITTED)))
    assert released.load_edge is Edge.RELEASE and not released.motion and released.memory.confirmed is Load.UNLOADED
    assert step(released.memory, sample(252, slot=Slot.RETREAT)).motion


def test_reset_without_proof_or_rearm_never_starts():
    decision = request()
    held = step(decision.memory, sample(250, slot=Slot.ATTACH_DWELL, stationary_reference=True)).memory
    assert step(held, sample(251, operator=Operator.RESET)).memory.phase is Phase.HOLD
    mismatched = Reconciliation(Load.HEAVY, 251, 250)
    assert step(held, sample(251, operator=Operator.RESET, reconciled=mismatched)).memory.uncertain
    proof = Reconciliation(Load.UNLOADED, 251, 250)
    reset = step(held, sample(251, operator=Operator.RESET, reconciled=proof))
    assert reset.memory.phase is Phase.IDLE and not reset.motion and not reset.memory.uncertain
    assert reset.memory.seq == decision.memory.seq
    assert step(reset.memory, sample(252, operator=Operator.START)).memory.phase is Phase.IDLE
    arm = step(reset.memory, sample(252, operator=Operator.ARM))
    assert not arm.motion and arm.memory.phase is Phase.ARMED


def test_repeated_control_tick_faults_and_never_acts():
    with_tick = pick()
    outcome = step(with_tick, sample(1, slot=Slot.PICK))
    assert outcome.abort and not outcome.motion
