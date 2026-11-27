"""Pure payload protocol. Ticks share the inherited millisecond timebase."""
from dataclasses import dataclass, replace
from enum import Enum
from math import isfinite


DWELL_TICKS = 50
MAX_AGE = WAIT_TIMEOUT = 100
EDGE_SPEED = .02


class Load(Enum):
    UNLOADED = 0.
    LIGHT = .25
    HEAVY = .50


class Phase(Enum):
    IDLE = "idle"
    ARMED = "armed"
    PICK = "pick"
    WAIT_ATTACH = "wait_attach"
    CARRY = "carry"
    WAIT_RELEASE = "wait_release"
    RETREAT = "retreat"
    DONE = "done"
    HOLD = "hold"


class Slot(Enum):
    PICK = "pick"
    ATTACH_DWELL = "attach_dwell"
    CARRY = "carry"
    RELEASE_DWELL = "release_dwell"
    RETREAT = "retreat"
    END = "end"


class Edge(Enum):
    ATTACH = "attach"
    RELEASE = "release"


class Operator(Enum):
    RESET = "reset"
    ARM = "arm"
    START = "start"


class Status(Enum):
    COMMITTED = "committed"
    NOT_COMMITTED = "not_committed"


@dataclass(frozen=True, slots=True)
class Assignment:
    load: Load
    tick: int


@dataclass(frozen=True, slots=True)
class Request:
    seq: int
    tick: int
    edge: Edge
    load: Load


@dataclass(frozen=True, slots=True)
class Receipt:
    request: Request
    tick: int
    status: Status


@dataclass(frozen=True, slots=True)
class Reconciliation:
    load: Load
    tick: int
    hold_tick: int


@dataclass(frozen=True, slots=True)
class Sample:
    tick: int
    q: tuple
    speed: float
    slot: Slot | None = None
    stationary_reference: bool = False
    trigger: bool = False
    assignment: Assignment | None = None
    receipt: Receipt | None = None
    fault: str = ""
    operator: Operator | None = None
    reconciled: Reconciliation | None = None


@dataclass(frozen=True, slots=True)
class Memory:
    phase: Phase = Phase.IDLE
    confirmed: Load = Load.UNLOADED
    tick: int = -1
    seq: int = 0
    pending: Request | None = None
    last: Receipt | None = None
    dwell_since: int | None = None
    hold_q: tuple | None = None
    hold_tick: int = -1
    uncertain: bool = False
    reason: str = ""


@dataclass(frozen=True, slots=True)
class Decision:
    memory: Memory
    motion: bool = False
    request: Request | None = None
    load_edge: Edge | None = None
    duplicate: bool = False
    abort: bool = False


def _integer(value: object) -> bool:
    return type(value) is int and value >= 0


def _receipt_schema(receipt: object) -> bool:
    return (type(receipt) is Receipt and type(receipt.request) is Request
            and _integer(receipt.tick) and _integer(receipt.request.tick)
            and _integer(receipt.request.seq) and type(receipt.request.edge) is Edge
            and type(receipt.request.load) is Load and type(receipt.status) is Status)


def step(memory: Memory, sample: Sample) -> Decision:
    """Authorize only the requested route slot; faults win over all receipts."""
    tick = sample.tick

    def hold(reason: str, uncertainty: bool = False) -> Decision:
        return Decision(replace(memory, phase=Phase.HOLD, tick=tick if valid_tick else memory.tick,
                                pending=None, dwell_since=None, hold_q=sample.q, reason=reason,
                                hold_tick=tick if valid_tick else memory.tick,
                                uncertain=memory.uncertain or uncertainty or memory.pending is not None), abort=True)

    valid_tick = _integer(tick) and tick > memory.tick
    if memory.phase is Phase.HOLD:
        if not valid_tick:
            return Decision(memory)
        proof = sample.reconciled
        if (not sample.fault and sample.receipt is None and sample.operator is Operator.RESET
                and isfinite(sample.speed) and 0 <= sample.speed <= EDGE_SPEED
                and type(proof) is Reconciliation and type(proof.load) is Load
                and proof.load is memory.confirmed and _integer(proof.tick) and _integer(proof.hold_tick)
                and proof.hold_tick == memory.hold_tick and memory.hold_tick < proof.tick <= tick
                and tick - proof.tick <= MAX_AGE):
            return Decision(Memory(confirmed=memory.confirmed, tick=tick, seq=memory.seq, hold_q=sample.q))
        return Decision(replace(memory, tick=tick))
    if not valid_tick:
        return hold("nonmonotonic control tick")
    if sample.fault:
        return hold(sample.fault)

    phase = memory.phase
    waiting = phase in (Phase.WAIT_ATTACH, Phase.WAIT_RELEASE)
    receipt = sample.receipt
    duplicate = False
    if receipt is not None:
        if not _receipt_schema(receipt):
            return hold("malformed receipt", True)
        if not waiting and receipt == memory.last and tick - receipt.tick <= MAX_AGE:
            duplicate = True
        else:
            request = memory.pending
            if not waiting or request is None or receipt.request != request:
                return hold("unexpected or contradictory receipt", True)
            if (not request.tick < receipt.tick <= tick or tick - receipt.tick > MAX_AGE
                    or receipt.tick - request.tick > MAX_AGE or tick - request.tick > WAIT_TIMEOUT):
                return hold("late or future receipt")
            edge = Edge.ATTACH if phase is Phase.WAIT_ATTACH else Edge.RELEASE
            expected = Slot.ATTACH_DWELL if edge is Edge.ATTACH else Slot.RELEASE_DWELL
            if request.edge is not edge or sample.slot is not expected or not sample.stationary_reference:
                return hold("receipt outside matching stationary phase")
            if receipt.status is Status.NOT_COMMITTED:
                memory = replace(memory, pending=None)
                return hold("actuator did not commit")
            return Decision(replace(memory, tick=tick, phase=Phase.CARRY if edge is Edge.ATTACH else Phase.RETREAT,
                                    confirmed=request.load, pending=None, last=receipt, dwell_since=None), load_edge=edge)

    if waiting:
        expected = Slot.ATTACH_DWELL if phase is Phase.WAIT_ATTACH else Slot.RELEASE_DWELL
        if sample.slot is not expected or not sample.stationary_reference:
            return hold("route left pending dwell")
        if tick - memory.pending.tick >= WAIT_TIMEOUT:
            return hold("receipt timeout")
        return Decision(replace(memory, tick=tick))

    if phase in (Phase.IDLE, Phase.ARMED):
        if phase is Phase.IDLE and sample.operator is Operator.ARM:
            return Decision(replace(memory, tick=tick, phase=Phase.ARMED))
        if phase is Phase.ARMED and sample.operator is Operator.START:
            if memory.confirmed is not Load.UNLOADED:
                return hold("loaded restart unsupported")
            return Decision(replace(memory, tick=tick, phase=Phase.PICK, hold_q=None))
        return Decision(replace(memory, tick=tick))

    allowed = {Phase.PICK: (Slot.PICK, Slot.ATTACH_DWELL), Phase.CARRY: (Slot.CARRY, Slot.RELEASE_DWELL),
               Phase.RETREAT: (Slot.RETREAT, Slot.END), Phase.DONE: ()}
    if sample.slot not in allowed[phase]:
        return hold("forbidden route phase")
    dwell = sample.slot in (Slot.ATTACH_DWELL, Slot.RELEASE_DWELL)
    stationary = dwell and sample.stationary_reference and 0 <= sample.speed <= EDGE_SPEED
    since = (memory.dwell_since if memory.dwell_since is not None and tick == memory.tick + 1 else tick) if stationary else None
    if sample.trigger:
        if not dwell or since is None or tick - since < DWELL_TICKS:
            return hold("insufficient stationary dwell")
        edge = Edge.ATTACH if phase is Phase.PICK else Edge.RELEASE
        load = Load.UNLOADED
        if edge is Edge.ATTACH:
            assignment = sample.assignment
            if (type(assignment) is not Assignment or type(assignment.load) is not Load
                    or assignment.load is Load.UNLOADED or not _integer(assignment.tick)
                    or not 0 <= tick - assignment.tick <= MAX_AGE):
                return hold("invalid or stale task class")
            load = assignment.load
        elif sample.assignment is not None:
            return hold("unexpected release assignment")
        request = Request(memory.seq + 1, tick, edge, load)
        return Decision(replace(memory, tick=tick, seq=request.seq, pending=request, dwell_since=since,
                                phase=Phase.WAIT_ATTACH if edge is Edge.ATTACH else Phase.WAIT_RELEASE), request=request)
    return Decision(replace(memory, tick=tick, dwell_since=since,
                            phase=Phase.DONE if sample.slot is Slot.END else phase), motion=not dwell, duplicate=duplicate)
