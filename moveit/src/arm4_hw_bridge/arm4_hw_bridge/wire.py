"""Pure simulation boundary for a single A5 joint target."""
import math
import struct

from arm4_description.reference import NAMES

from . import host_link


def step(names, positions, duration, seq, timestamp_us=0):
    """Return one encoded frame, never open a transport."""
    if len(names) != len(NAMES) or len(positions) != len(NAMES) or set(names) != set(NAMES):
        raise ValueError("a command must specify every arm joint exactly once")
    by_name = dict(zip(names, positions))
    ordered = [by_name[name] for name in NAMES]
    if not all(map(math.isfinite, ordered)) or not math.isfinite(duration) or duration <= 0:
        raise ValueError("finite positions and a positive finite duration are required")
    try:
        payload = host_link.p_move_joint(ordered, duration)
        if struct.unpack("<5f", payload)[-1] <= 0:
            raise ValueError("duration underflows float32")
        return host_link.encode_frame(host_link.CMD_MOVE_JOINT, seq, payload, timestamp_us)
    except (OverflowError, struct.error) as exc:
        raise ValueError("command is outside the wire field ranges") from exc
