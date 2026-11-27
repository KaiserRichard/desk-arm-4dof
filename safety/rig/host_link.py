"""Pi-side (host) implementation of the ARM_A5 command protocol.

Independent Python re-implementation of the WBR usb_link framing used by the
firmware (fw/firmware/usb_link.c, byte-identical copy of FW11 usb_link.c):
18-byte little-endian header, CRC-32C (Castagnoli, reflected 0x82F63B78) over
header+payload, COBS, 0x00 delimiter. Message ids are defined in
fw/firmware/arm_proto.h. Nothing here calls the C encoder, so every FIL run is
also a wire-compatibility test between the Pi side and the firmware.
"""
from __future__ import annotations

import struct

VER_MAJOR, VER_MINOR = 1, 0
HEADER = struct.Struct("<BBBBIQH")  # 18 bytes
assert HEADER.size == 18

CMD_ARM, CMD_MOVE_JOINT, CMD_MOVE_POSE = 0x21, 0x22, 0x23
CMD_STOP, CMD_HOME, CMD_STATUS = 0x24, 0x25, 0x26
CMD_PAYLOAD, CMD_CTRL_MODE = 0x27, 0x28
MSG_STATUS, MSG_ACK = 0xA1, 0xA2

ACK_NAMES = {0: "OK", 1: "BAD_LEN", 2: "BAD_STATE", 3: "JOINT_LIMIT",
             4: "POSE_MISMATCH", 5: "QUEUE_FULL", 6: "BAD_VALUE", 7: "UNKNOWN_MSG"}
STATE_NAMES = {0: "IDLE", 1: "ARMED", 2: "HOMING", 3: "RUN", 4: "FAULT"}
REASON_NAMES = {0: "NONE", 1: "POWER_ON", 2: "ARM_CMD", 3: "DISARM_CMD", 4: "HOME_CMD",
                5: "HOMED", 6: "HOST_LOSS", 7: "STOP_CMD", 8: "RESET", 9: "ESTOP",
                10: "JOINT_LIMIT", 11: "VEL_LIMIT", 12: "TORQUE_SAT", 13: "TRACKING",
                14: "SENSOR_INVALID", 15: "NONFINITE"}
FLAG_HOMED, FLAG_BRAKING, FLAG_HOST_LOST = 1, 2, 4
FLAG_TORQUE_EN, FLAG_ESTOP, FLAG_CT_MODE, FLAG_TRAJ_IDLE = 8, 16, 32, 64
REASON_NAMES[16] = "DRIVE_FAULT"            # A5B
PHASE_NAMES = {0: "NONE", 1: "STOP", 2: "HOLD", 3: "POWERDOWN", 4: "BRAKED", 5: "OFF"}  # A5B
STATUS_LEN = 88                             # A5B: A5 84 B + u8 phase, u8 brake, u16 rsv


def _crc32c_table():
    table = []
    for n in range(256):
        c = n
        for _ in range(8):
            c = (c >> 1) ^ 0x82F63B78 if c & 1 else c >> 1
        table.append(c)
    return table


_CRC_TABLE = _crc32c_table()


def crc32c(data: bytes) -> int:
    c = 0xFFFFFFFF
    for b in data:
        c = (c >> 8) ^ _CRC_TABLE[(c ^ b) & 0xFF]
    return c ^ 0xFFFFFFFF


assert crc32c(b"123456789") == 0xE3069283  # standard CRC-32C check value


def cobs_encode(data: bytes) -> bytes:
    out, block = bytearray(), bytearray()
    for b in data:
        if b == 0:
            out += bytes([len(block) + 1]) + block
            block = bytearray()
        else:
            block.append(b)
            if len(block) == 254:
                out += bytes([255]) + block
                block = bytearray()
    out += bytes([len(block) + 1]) + block
    return bytes(out)


def cobs_decode(data: bytes) -> bytes:
    out, i = bytearray(), 0
    while i < len(data):
        code = data[i]
        if code == 0 or i + code > len(data):
            raise ValueError("bad COBS")
        out += data[i + 1:i + code]
        i += code
        if code < 255 and i < len(data):
            out.append(0)
    return bytes(out)


def encode_frame(msg_type: int, seq: int, payload: bytes = b"", t_us: int = 0) -> bytes:
    raw = HEADER.pack(VER_MAJOR, VER_MINOR, msg_type, 0, seq, t_us, len(payload)) + payload
    raw += struct.pack("<I", crc32c(raw))
    return cobs_encode(raw) + b"\x00"


def decode_frame(cobs_bytes: bytes):
    raw = cobs_decode(cobs_bytes)
    if len(raw) < 22:
        raise ValueError("short frame")
    body, crc = raw[:-4], struct.unpack("<I", raw[-4:])[0]
    if crc32c(body) != crc:
        raise ValueError("crc")
    vmaj, _vmin, msg, _flags, seq, t_us, plen = HEADER.unpack(body[:18])
    if vmaj != VER_MAJOR or plen != len(body) - 18:
        raise ValueError("header")
    return msg, seq, t_us, body[18:]


def parse_status(p: bytes) -> dict:
    if len(p) != STATUS_LEN:
        raise ValueError("status length")
    state, reason, flags, depth, t_ms, last_seq, ack_code, ack_msg, nacks = \
        struct.unpack("<BBBBIIBBH", p[:16])
    f = struct.unpack("<17f", p[16:84])
    phase, brake, _rsv = struct.unpack("<BBH", p[84:88])
    return dict(state=state, reason=reason, flags=flags, depth=depth, time_ms=t_ms,
                last_seq=last_seq, ack_code=ack_code, ack_msg=ack_msg, nacks=nacks,
                q=f[0:4], qd=f[4:8], tau=f[8:12], q_ref=f[12:16], payload_kg=f[16],
                fault_phase=phase, brake_release=brake)


def parse_ack(p: bytes) -> dict:
    seq, msg, code, _rsv, dur = struct.unpack("<IBBHf", p)
    return dict(seq=seq, msg=msg, code=code, duration=dur)


class Deframer:
    """Byte-stream splitter on the 0x00 delimiter."""

    def __init__(self):
        self.buf = bytearray()
        self.errors = 0

    def feed(self, data: bytes):
        frames = []
        for b in data:
            if b == 0:
                if self.buf:
                    try:
                        frames.append(decode_frame(bytes(self.buf)))
                    except ValueError:
                        self.errors += 1
                self.buf = bytearray()
            else:
                self.buf.append(b)
        return frames


# ---- payload builders -------------------------------------------------------
def p_arm(action: int) -> bytes:
    return bytes([action])


def p_move_joint(q, duration: float) -> bytes:
    return struct.pack("<5f", *q, duration)


def p_move_pose(pose, q, duration: float) -> bytes:
    return struct.pack("<9f", *pose, *q, duration)


def p_payload(kg: float) -> bytes:
    return struct.pack("<f", kg)


def p_mode(mode: int) -> bytes:
    return bytes([mode])
