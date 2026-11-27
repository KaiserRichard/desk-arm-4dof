"""Print a reproducible receipt for the existing native library and wire layout."""

import argparse
import ctypes
import hashlib
import json
import platform
import struct
import subprocess

import mujoco
import numpy as np
import scipy

import run_cell as cell


def describe_type(kind):
    if kind is None:
        return "void"
    if issubclass(kind, ctypes.Array):
        return f"{describe_type(kind._type_)}[{kind._length_}]"
    if issubclass(kind, ctypes._Pointer):
        return f"{describe_type(kind._type_)}*"
    return kind.__name__


def receipt(profile):
    codec, fil = cell.codec, cell.fil
    library = cell.NATIVE_LIBRARIES[profile]
    fw = fil.Firmware(library)
    fw.init(fil.mechanics.LOAD_BRAKES)
    names = subprocess.check_output(["nm", "-D", "--defined-only", str(library)], text=True)
    symbols = sorted(line.split()[-1] for line in names.splitlines())
    functions = ("init2", "tick2", "rx", "tx", "get_ref", "reason", "flags", "timing", "tau_max", "vel_max", "soft_limits")
    signatures = {}
    for name in functions:
        symbol = "arm_fil_" + name
        entry = getattr(fw.lib, symbol)
        signatures[symbol] = dict(params=list(map(describe_type, entry.argtypes or [])), returns=describe_type(entry.restype))
    return dict(provenance="[COMPUTED]", native_profile=profile, arch=platform.machine(),
                python=platform.python_version(), mujoco=mujoco.__version__, numpy=np.__version__, scipy=scipy.__version__,
                native_sha256=hashlib.sha256(library.read_bytes()).hexdigest(), exported_symbols=symbols,
                app_size_bytes=fw.lib.arm_fil_init2(0, fil.mechanics.LOAD_BRAKES, 0), native_call_signatures=signatures,
                joint_order=cell.JOINT_NAMES, home_rad=fil.HOME_Q.tolist(), soft_min_rad=fw.pos_min.tolist(),
                soft_max_rad=fw.pos_max.tolist(), velocity_cap_rad_s=fw.vel_max.tolist(), torque_cap_nm=fw.tau_max.tolist(),
                brake_engage_release_ramp_ms=[fw.engage_ms, fw.release_ms, fw.ramp_ms],
                wire=dict(major=codec.VER_MAJOR, minor=codec.VER_MINOR, header_format=codec.HEADER.format,
                          status_bytes=codec.STATUS_LEN, ack_bytes=struct.calcsize("<IBBHf"),
                          motion_payload_bytes=len(codec.p_move_joint(fil.HOME_Q, 1.)), payload_bytes=len(codec.p_payload(.5)),
                          boundaries=["COBS zero-delimited", "CRC32C", "little-endian", "ACK command sequence distinct from TX sequence"]))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("profile", choices=cell.NATIVE_LIBRARIES)
    print(json.dumps(receipt(parser.parse_args().profile), indent=2, sort_keys=True, allow_nan=False))
