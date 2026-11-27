import struct

import pytest

from arm4_description.reference import NAMES
from arm4_hw_bridge.host_link import CMD_MOVE_JOINT, Deframer, decode_frame, encode_frame, p_move_joint
from arm4_hw_bridge.wire import step


def test_host_roundtrip_reorders_joints():
    positions = (0.25, -0.5, 1.0, -1.25)
    frame = step(NAMES[::-1], positions[::-1], 1.5, 19, 1500)
    assert frame == encode_frame(CMD_MOVE_JOINT, 19, p_move_joint(positions, 1.5), 1500)
    message, seq, timestamp, payload = decode_frame(frame[:-1])
    assert (message, seq, timestamp) == (CMD_MOVE_JOINT, 19, 1500)
    assert struct.unpack("<5f", payload) == (*positions, 1.5)
    deframer = Deframer()
    assert deframer.feed(frame[:7]) == []
    assert deframer.feed(frame[7:]) == [(message, seq, timestamp, payload)]


@pytest.mark.parametrize("names,positions,duration", [
    (NAMES, (0, 0, 0, float("nan")), 1),
    (NAMES, (0, 0, 0, 0), 0),
    (NAMES, (0, 0, 0, 0), 1e-80),
    (NAMES, (0, 0, 0, 1e80), 1),
    (NAMES[:-1] + NAMES[:1], (0, 0, 0, 0), 1),
])
def test_rejects_invalid_goals(names, positions, duration):
    with pytest.raises(ValueError):
        step(names, positions, duration, 0)
