"""ARM_A5 firmware-in-the-loop (FIL) rig.

The compiled firmware library (fw/build/libarm_fil.so: the same arm_app.c
pipeline as the STM32H723 image -- usb_link RX, safety FSM, quintic trajectory,
PD+gravity / computed torque, output guard, telemetry TX) steps a MuJoCo arm4
plant at 1 kHz. Style follows WBR FW11 tests/fil/run_fil.py (ctypes shared lib,
one scripted scenario per case, pass/fail per case, summary at the end).

Loop timing, tick k (t = k ms):
  1. host script runs, emits protocol frames (Pi side, host_link.py) -> firmware RX;
  2. firmware ticks on the plant state sampled at t_k, returns tau_k;
  3. firmware TX bytes -> host deframer (STATUS / ACK);
  4. the plant integrates [t_k, t_k+1] with tau_{k-1}: a 1 ms (one tick)
     command-to-actuation delay [ASSUMED, requested], except a modeled wired
     e-stop torque inhibit which bypasses that delay [ASSUMED].
Before the first torque-enabled command reaches the plant, the plant is held
at REST_Q, modelling the unpowered arm resting on a mechanical stop [ASSUMED].

Cases: inherited tracking/fault scenarios, loaded full-reach faults and fast host loss.
Usage (WSL):  source ~/venvs/wbs/bin/activate; python rig/run_fil.py
"""
from __future__ import annotations

import argparse
import csv
import ctypes
import hashlib
import json
import os
import sys
import time
from pathlib import Path

import mujoco
import numpy as np

RIG = Path(__file__).resolve().parent
ROOT = RIG.parent
sys.path.insert(0, str(RIG))

import host_link as hl  # noqa: E402
import fault_plant as mechanics  # noqa: E402
from arm4 import kin  # noqa: E402  (byte-identical copy of ARM_A1 arm4/)
from arm4 import model as arm_model  # noqa: E402

LIB_PATH = Path(os.environ.get("ARM_FIL_LIBRARY", str(ROOT / "fw" / "build" / "libarm_fil.so")))
MODEL_XML = RIG / "arm4" / "arm4.xml"
LOG_DIR = ROOT / "logs" / "fil"

# ---- rig parameters (tags repeated in ARM_A5_REPORT.md) ----------------------
HEARTBEAT_MS = 20                       # host CMD_STATUS period [ASSUMED]
REST_Q = (0.0, 1.30, -2.10, 0.80)       # power-on rest pose, rad [ASSUMED]
HOME_Q = np.deg2rad([-30.0, 65.0, -100.0, 35.0])  # [FROM FILE] ARM_A2 (ASSUMED there)
PAYLOAD_KG = 0.5                        # [ASSUMED, requested]
DWELL_MS = 150                          # pickup/place dwell [FROM FILE] ARM_A2
# Pick-and-place waypoints (x, y, z, pitch) m/rad and durations s [FROM FILE] ARM_A2
ABOVE = (0.27, -0.09, 0.22, 0.0)
DOWN = (0.27, -0.09, 0.13, 0.0)
LIFT = (0.27, -0.09, 0.26, 0.0)
PLACE = (0.23, 0.16, 0.16, 0.0)
# Mid-move motion for host-loss / e-stop: offset from home, rad, 1.2 s [ASSUMED]
FAR_OFFSET = np.array([1.2, -0.5, 0.6, -0.4])
FAR_DURATION_S = 1.2
EVENT_AFTER_MS = 500                    # event time into the 1.2 s move [ASSUMED]
# Gate thresholds (fixed before running)
RMS_NOMINAL_MM = 2.0                    # [FROM FILE] ARM_A2 nominal line gate
RMS_MASS_ERR_MM = 5.0                   # [FROM FILE] ARM_A2 mass-error gate
HOLD_DRIFT_RAD = 2.0e-3                 # host-loss hold drift [ASSUMED]
REST_VEL = 0.05                         # [FROM FILE] fw cfg rest_vel_rad_s
FAST_MIN_FRACTION = 0.5                 # [ASSUMED] minimum cap fraction on watchdog trip
LIMIT_PUSH_NM = 3.0                     # wrist disturbance for joint-limit case [ASSUMED]
LIMIT_PUSH_RAMP_MS = 200                # [ASSUMED]

ST_IDLE, ST_ARMED, ST_HOMING, ST_RUN, ST_FAULT = 0, 1, 2, 3, 4
RSN_HOST_LOSS, RSN_ESTOP, RSN_JOINT_LIMIT, RSN_DRIVE_FAULT = 6, 9, 10, 16
PH_NONE, PH_STOP, PH_HOLD, PH_POWERDOWN, PH_BRAKED, PH_OFF = range(6)
PHASE_NAMES = ("NONE", "STOP", "HOLD", "POWERDOWN", "BRAKED", "OFF")


class RigError(RuntimeError):
    pass


def sha16(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()[:16]


# ---- firmware wrapper -------------------------------------------------------
class Firmware:
    D4 = ctypes.c_double * 4
    D12 = ctypes.c_double * 12

    def __init__(self, path: Path):
        if not path.is_file():
            raise FileNotFoundError(f"firmware library not found: {path}")
        lib = ctypes.CDLL(str(path))
        u8p = ctypes.POINTER(ctypes.c_uint8)
        lib.arm_fil_init2.argtypes = [ctypes.c_int] * 3
        lib.arm_fil_init2.restype = ctypes.c_int
        lib.arm_fil_rx.argtypes, lib.arm_fil_rx.restype = [u8p, ctypes.c_int], None
        lib.arm_fil_tick2.argtypes = [self.D4, self.D4, ctypes.c_int, ctypes.c_int,
                                     ctypes.c_int, self.D4, ctypes.c_int * 2]
        lib.arm_fil_tick2.restype = ctypes.c_int
        lib.arm_fil_tx.argtypes, lib.arm_fil_tx.restype = [u8p, ctypes.c_int], ctypes.c_int
        lib.arm_fil_get_ref.argtypes, lib.arm_fil_get_ref.restype = [self.D12], None
        lib.arm_fil_reason.restype = ctypes.c_int
        lib.arm_fil_flags.restype = ctypes.c_int
        lib.arm_fil_tau_max.argtypes, lib.arm_fil_tau_max.restype = [self.D4], None
        lib.arm_fil_soft_limits.argtypes = [self.D4, self.D4]
        lib.arm_fil_soft_limits.restype = None
        lib.arm_fil_vel_max.argtypes, lib.arm_fil_vel_max.restype = [self.D4], None
        lib.arm_fil_timing.argtypes, lib.arm_fil_timing.restype = [ctypes.c_uint32 * 3], None
        self.lib = lib
        self._txbuf = (ctypes.c_uint8 * 8192)()

    def init(self, brake_mask):
        self.lib.arm_fil_init2(0, brake_mask, 0)
        tau, vel = self.D4(), self.D4()
        self.lib.arm_fil_tau_max(tau)
        self.lib.arm_fil_vel_max(vel)
        timing = (ctypes.c_uint32 * 3)()
        self.lib.arm_fil_timing(timing)
        self.engage_ms, self.release_ms, self.ramp_ms = timing[:]
        lo, hi = self.D4(), self.D4()
        self.lib.arm_fil_soft_limits(lo, hi)
        self.tau_max, self.vel_max = np.array(tau[:]), np.array(vel[:])
        self.pos_min, self.pos_max = np.array(lo[:]), np.array(hi[:])

    def rx(self, data: bytes):
        if data:
            buf = (ctypes.c_uint8 * len(data)).from_buffer_copy(data)
            self.lib.arm_fil_rx(buf, len(data))

    def tick(self, q, qd, estop_open: bool, drive_fault: bool):
        out = self.D4()
        io = (ctypes.c_int * 2)()
        state = self.lib.arm_fil_tick2(self.D4(*q), self.D4(*qd), 1, int(estop_open),
                                      int(drive_fault), out, io)
        return state, np.array(out[:]), io[0], io[1]

    def tx(self) -> bytes:
        n = self.lib.arm_fil_tx(self._txbuf, len(self._txbuf))
        return bytes(self._txbuf[:n])

    def ref(self):
        r = self.D12()
        self.lib.arm_fil_get_ref(r)
        a = np.array(r[:])
        return a[0:4], a[4:8]

    def reason(self) -> int:
        return int(self.lib.arm_fil_reason())

    def flags(self) -> int:
        return int(self.lib.arm_fil_flags())


# ---- plant ------------------------------------------------------------------
class Plant:
    def __init__(self, mass_scale: float = 1.0):
        m = mujoco.MjModel.from_xml_path(str(MODEL_XML))
        self.pid = m.body("payload").id
        structure = [b for b in range(1, m.nbody) if b != self.pid]
        # Same +/-20 % structural perturbation as ARM_A2 sim.py [FROM FILE]:
        m.body_mass[structure] *= mass_scale
        m.body_inertia[structure] *= mass_scale
        m.dof_armature[:] = mass_scale * mechanics.GEAR_RATIO**2 * mechanics.ROTOR_INERTIA
        m.dof_damping[:] = mechanics.OUTPUT_VISCOUS + mechanics.GEAR_RATIO**2 * mechanics.ROTOR_VISCOUS
        m.dof_frictionloss[:] = mechanics.OUTPUT_COULOMB
        self.model, self.data = m, mujoco.MjData(m)
        mujoco.mj_setConst(m, self.data)
        self.site = m.site("tool").id
        self.payload_kg = 0.0

    def set_payload(self, kg: float):
        # mj_setConst overwrites qpos with qpos0: keep the physical state.
        d = self.data
        qpos, qvel, t = d.qpos.copy(), d.qvel.copy(), d.time
        self.model.body_mass[self.pid] = kg
        mujoco.mj_setConst(self.model, d)
        d.qpos[:], d.qvel[:], d.time = qpos, qvel, t
        mujoco.mj_forward(self.model, d)
        self.payload_kg = kg

    def tool_pos(self):
        mujoco.mj_kinematics(self.model, self.data)
        return self.data.site_xpos[self.site].copy()


def plant_payload_check() -> float:
    """Runtime payload change == compiled-in payload (same M and bias)."""
    rng = np.random.default_rng(5)
    p = Plant()
    p.set_payload(PAYLOAD_KG)
    ref = arm_model.load_model(PAYLOAD_KG)
    ref.dof_armature[:] = p.model.dof_armature
    dref = mujoco.MjData(ref)
    worst = 0.0
    for _ in range(50):
        q = rng.uniform(-1.5, 1.5, 4)
        qd = rng.uniform(-3, 3, 4)
        for mm, dd in ((p.model, p.data), (ref, dref)):
            dd.qpos[:], dd.qvel[:] = q, qd
            mujoco.mj_forward(mm, dd)
        Ma, Mb = np.zeros((4, 4)), np.zeros((4, 4))
        mujoco.mj_fullM(p.model, Ma, p.data.qM)
        mujoco.mj_fullM(ref, Mb, dref.qM)
        worst = max(worst, float(np.max(np.abs(Ma - Mb))),
                    float(np.max(np.abs(p.data.qfrc_bias - dref.qfrc_bias))))
    return worst


def check_hardware_stops():
    travel = []
    for joint in range(len(REST_Q)):
        for direction in (-1, 1):
            plant = Plant()
            model, data = plant.model, plant.data
            endpoint = model.jnt_range[joint, int(direction > 0)]
            data.qpos[:] = REST_Q
            data.qpos[joint] = endpoint - direction * 0.005
            data.qvel[joint] = direction * 0.4
            q_start = data.qpos[joint]
            active = False
            clearance = float("inf")
            for _ in range(200):
                mujoco.mj_forward(model, data)
                data.ctrl[:] = data.qfrc_bias
                data.ctrl[joint] += direction * 0.8
                mujoco.mj_step(model, data)
                active |= bool(np.any(data.efc_type[:data.nefc] == mujoco.mjtConstraint.mjCNSTR_LIMIT_JOINT))
                clearance = min(clearance, direction * (endpoint - data.qpos[joint]))
            travel.append(dict(joint=joint, direction=direction, limit_active=active,
                               min_clearance_rad=float(clearance),
                               pass_check=bool(active and 0.0 <= clearance < model.jnt_margin[joint]
                                               and direction * (data.qpos[joint] - q_start) > 0.0)))
    return travel


# ---- host (Pi side) ---------------------------------------------------------
class Host:
    def __init__(self, run, script):
        self.run = run
        self.seq = 1
        self.out = bytearray()
        self.alive = True
        self.status = None
        self.status_rx = 0
        self.acks = {}
        self.deframer = hl.Deframer()
        self.k = 0
        self.last_tx_ms = None
        self.done = False
        self.error = None
        self.gen = script(self, run)

    # transport
    def send(self, msg: int, payload: bytes = b""):
        if not self.alive:
            return None
        seq = self.seq
        self.seq += 1
        self.out += hl.encode_frame(msg, seq, payload, t_us=self.k * 1000)
        self.last_tx_ms = self.k
        self.run.tx_ticks.append((self.k, seq, msg, payload.hex()))
        return seq

    def tick(self, k: int) -> bytes:
        self.k = k
        if self.alive and k % HEARTBEAT_MS == 0:
            self.send(hl.CMD_STATUS)
        if not self.done:
            try:
                next(self.gen)
            except StopIteration:
                self.done = True
            except RigError as e:
                self.done, self.error = True, str(e)
        b = bytes(self.out)
        self.out.clear()
        return b

    def feed(self, data: bytes):
        for msg, _seq, _t, p in self.deframer.feed(data):
            if msg == hl.MSG_STATUS:
                self.status = hl.parse_status(p)
                self.status_rx += 1
            elif msg == hl.MSG_ACK:
                a = hl.parse_ack(p)
                self.acks[a["seq"]] = a

    # script helpers (generators)
    def wait_ms(self, ms):
        t0 = self.k
        while self.k - t0 < ms:
            yield

    def wait_until(self, pred, timeout_ms, what):
        t0 = self.k
        while not pred():
            if self.k - t0 > timeout_ms:
                raise RigError(f"timeout waiting for {what} at t={self.k} ms")
            yield

    def cmd(self, msg, payload=b"", expect=0, label=""):
        seq = self.send(msg, payload)
        if seq is None:
            raise RigError("send while host link is down")
        yield from self.wait_until(lambda: seq in self.acks, 50, f"ack of 0x{msg:02X}")
        a = self.acks[seq]
        self.run.event(f"ack {label or hex(msg)}", code=hl.ACK_NAMES[a["code"]],
                       duration_s=round(a["duration"], 4))
        if expect is not None and a["code"] != expect:
            raise RigError(f"{label}: ack {hl.ACK_NAMES[a['code']]} != {hl.ACK_NAMES[expect]}")
        return a

    def st(self):
        return -1 if self.status is None else self.status["state"]

    def wait_state(self, state, timeout_ms, what):
        yield from self.wait_until(lambda: self.st() == state, timeout_ms, what)

    def wait_idle(self, timeout_ms=10000):
        t0 = self.k
        yield from self.wait_until(
            lambda: self.status is not None and self.status["time_ms"] > t0 and
            self.status["state"] == ST_RUN and (self.status["flags"] & hl.FLAG_TRAJ_IDLE),
            timeout_ms, "trajectory idle")

    def ik_near(self, pose, q_near):
        sols = kin.ik(pose)
        lo, hi = self.run.fw.pos_min, self.run.fw.pos_max
        ok = [s for s in sols if np.all(s > lo) and np.all(s < hi)]
        if not ok:
            raise RigError(f"no IK solution inside soft limits for {pose}")
        return min(ok, key=lambda s: float(np.max(np.abs(s - q_near))))


# ---- one simulation run -----------------------------------------------------
class Run:
    def __init__(self, fw: Firmware, name: str, script, mass_scale=1.0, max_s=20.0,
                 brake_mask=mechanics.LOAD_BRAKES):
        self.fw, self.name, self.mass_scale = fw, name, mass_scale
        fw.init(brake_mask)
        self.plant = Plant(mass_scale)
        self.brakes = mechanics.BrakeBank(self.plant.model, brake_mask, fw.engage_ms, fw.release_ms)
        d = self.plant.data
        d.qpos[:] = REST_Q
        d.qvel[:] = 0.0
        self.k = 0
        self.max_k = int(max_s * 1000)
        self.tau_pending = np.zeros(4)
        self.pending_enabled = False
        self.frozen = True
        self.estop = False
        self.drive_fault = False
        self.dist = np.zeros(4)
        self.events, self.marks, self.rows = [], {}, []
        self.tx_ticks = []
        self.host = Host(self, script)

    def event(self, what, **kw):
        self.events.append(dict(t_ms=self.k, what=what, **kw))

    def mark(self, key, **details):
        self.marks[key] = self.k
        self.event(key, **details)

    def step(self):
        k, p, d = self.k, self.plant, self.plant.data
        self.fw.rx(self.host.tick(k))
        q, qd = d.qpos.copy(), d.qvel.copy()
        tool = p.tool_pos()
        state, tau, brake_release, phase = self.fw.tick(q, qd, self.estop, self.drive_fault)
        brake_engaged = self.brakes.step(k, brake_release)
        q_ref, qd_ref = self.fw.ref()
        reason, flags = self.fw.reason(), self.fw.flags()
        self.host.feed(self.fw.tx())
        applied = np.zeros_like(tau) if self.estop else self.tau_pending
        if self.frozen and self.pending_enabled:
            self.frozen = False
        self.tau_pending = applied.copy() if self.estop else tau.copy()
        self.pending_enabled = state in (ST_ARMED, ST_HOMING, ST_RUN)
        d.ctrl[:] = applied
        d.qfrc_applied[:] = self.dist
        if self.frozen:
            d.qvel[:] = 0.0
        else:
            mujoco.mj_step(p.model, d)
        ref_tool = kin.fk(q_ref)[:3]
        self.rows.append((k, state, reason, flags, *q, *qd, *q_ref, *qd_ref, *tau, *applied,
                          *tool, *ref_tool, float(np.linalg.norm(tool - ref_tool) * 1e3),
                          p.payload_kg, int(self.estop), self.dist[3], phase, brake_release,
                          brake_engaged, int(self.drive_fault)))
        self.k += 1

    def run(self):
        t0 = time.perf_counter()
        while self.k < self.max_k and not self.host.done:
            self.step()
        self.wall_s = time.perf_counter() - t0
        if self.k >= self.max_k and not self.host.done:
            self.host.error = self.host.error or "run exceeded max duration"
        self.arr = np.array(self.rows, dtype=float)
        mj_warn = int(sum(w.number for w in self.plant.data.warning))
        self.mj_warnings = mj_warn
        return self

    # columns
    COLS = (["t_ms", "state", "reason", "fw_flags"] + [f"q{j}" for j in range(4)] +
            [f"qd{j}" for j in range(4)] + [f"qref{j}" for j in range(4)] +
            [f"qdref{j}" for j in range(4)] + [f"tau_cmd{j}" for j in range(4)] +
            [f"tau_applied{j}" for j in range(4)] + ["tool_x", "tool_y", "tool_z",
            "ref_x", "ref_y", "ref_z", "tool_err_mm", "plant_payload_kg", "estop_open",
            "dist_wrist_Nm", "fault_phase", "brake_release", "brake_engaged", "drive_fault"])

    def col(self, name):
        return self.arr[:, self.COLS.index(name)]

    def cols(self, prefix):
        return np.stack([self.col(f"{prefix}{j}") for j in range(4)], axis=1)

    def save_csv(self):
        LOG_DIR.mkdir(parents=True, exist_ok=True)
        path = LOG_DIR / f"{self.name}.csv"
        with path.open("w", newline="") as f:
            w = csv.writer(f)
            w.writerow(self.COLS)
            w.writerows(self.rows)
        with path.with_suffix(".events.csv").open("w", newline="") as f:
            w = csv.writer(f)
            w.writerow(("t_ms", "what", "details_json"))
            for event in self.events:
                details = {key: value for key, value in event.items() if key not in ("t_ms", "what")}
                w.writerow((event["t_ms"], event["what"], json.dumps(details)))
        with path.with_suffix(".tx.csv").open("w", newline="") as f:
            w = csv.writer(f)
            w.writerow(("t_ms", "seq", "msg", "payload_hex"))
            w.writerows(self.tx_ticks)
        with path.with_suffix(".terminal.csv").open("w", newline="") as f:
            w = csv.writer(f)
            w.writerow(self.COLS[:4 + 8])
            w.writerow((self.k, *self.rows[-1][1:4], *self.plant.data.qpos, *self.plant.data.qvel))
        return path

    def window(self, a, b):
        t = self.col("t_ms")
        return (t >= self.marks[a]) & (t <= self.marks[b])

    def tracking(self, a, b):
        m = self.window(a, b)
        e = self.cols("q")[m] - self.cols("qref")[m]
        err = self.col("tool_err_mm")[m]
        return dict(
            window_ms=[self.marks[a], self.marks[b]],
            tool_rms_mm=float(np.sqrt(np.mean(err ** 2))),
            tool_peak_mm=float(err.max()),
            tool_final_mm=float(err[-1]),
            joint_rms_mrad=[float(v) for v in np.sqrt(np.mean(e ** 2, axis=0)) * 1e3],
            joint_peak_mrad=[float(v) for v in np.max(np.abs(e), axis=0) * 1e3])

    def torque_stats(self):
        tau = self.cols("tau_cmd")
        app = self.cols("tau_applied")
        lim = self.fw.tau_max
        frac = np.max(np.abs(tau) / lim)
        sat = int(np.sum(np.any(np.abs(tau) >= lim * (1 - 1e-6), axis=1)))
        return dict(max_torque_fraction=float(frac),
                    max_applied_fraction=float(np.max(np.abs(app) / lim)),
                    saturated_samples=sat,
                    torque_within_limit=bool(np.all(np.abs(tau) <= lim + 1e-6) and
                                             np.all(np.abs(app) <= lim + 1e-6)),
                    peak_torque_Nm=[float(v) for v in np.max(np.abs(tau), axis=0)],
                    max_velocity_fraction=float(np.max(np.abs(self.cols("qd")) /
                                                       self.fw.vel_max)))

    def first_tick(self, cond):
        idx = np.nonzero(cond)[0]
        return None if idx.size == 0 else int(self.col("t_ms")[idx[0]])


# ---- scripts ----------------------------------------------------------------
def preamble(h: Host, run: Run, mode: int, payload: float):
    yield from h.cmd(hl.CMD_CTRL_MODE, hl.p_mode(mode), label="ctrl_mode")
    if payload > 0:
        run.plant.set_payload(payload)
        yield from h.cmd(hl.CMD_PAYLOAD, hl.p_payload(payload), label="payload")
    yield from h.cmd(hl.CMD_ARM, hl.p_arm(1), label="arm")
    yield from h.wait_state(ST_ARMED, 100, "ARMED")
    yield from h.cmd(hl.CMD_HOME, label="home")
    yield from h.wait_state(ST_RUN, 10000, "RUN after homing")
    run.mark("homed")
    yield from h.wait_ms(100)


def make_pick_place(mode: int):
    def script(h: Host, run: Run):
        yield from preamble(h, run, mode, 0.0)
        run.mark("cycle_start")
        q_cur = HOME_Q.copy()
        legs = [("home_to_above", ABOVE, 0.8, None), ("above_to_down", DOWN, 0.7, "grasp"),
                ("down_to_lift", LIFT, 0.8, None), ("lift_to_place", PLACE, 1.0, "release")]
        for label, pose, dur, action in legs:
            q = h.ik_near(pose, q_cur)
            yield from h.cmd(hl.CMD_MOVE_POSE, hl.p_move_pose(pose, q, dur), label=label)
            yield from h.wait_idle()
            q_cur = q
            if action == "grasp":
                yield from h.wait_ms(DWELL_MS)
                run.plant.set_payload(PAYLOAD_KG)      # object attached in the plant ...
                yield from h.cmd(hl.CMD_PAYLOAD, hl.p_payload(PAYLOAD_KG), label="grasp_payload")
                yield from h.wait_ms(DWELL_MS)
            elif action == "release":
                yield from h.wait_ms(DWELL_MS)
                run.plant.set_payload(0.0)
                yield from h.cmd(hl.CMD_PAYLOAD, hl.p_payload(0.0), label="release_payload")
                yield from h.wait_ms(DWELL_MS)
        yield from h.cmd(hl.CMD_MOVE_JOINT, hl.p_move_joint(HOME_Q, 1.0), label="place_to_home")
        yield from h.wait_idle()
        yield from h.wait_ms(250)
        run.mark("cycle_end")
    return script


def far_target():
    return HOME_Q + FAR_OFFSET


def host_loss_move(h: Host, run: Run, fast=False):
    yield from preamble(h, run, 1, PAYLOAD_KG)
    run.mark("move_start")
    target = HOME_Q + np.array([2.3, -0.95, 1.1, -0.65]) if fast else far_target()
    ack = yield from h.cmd(hl.CMD_MOVE_JOINT, hl.p_move_joint(target, 0.0 if fast else FAR_DURATION_S),
                           label="fast_move" if fast else "far_move")
    yield from h.wait_ms(round(ack["duration"] * 500) - 150 if fast else EVENT_AFTER_MS)
    run.marks["last_host_frame"] = h.last_tx_ms
    h.alive = False
    run.mark("host_loss", last_host_frame_ms=h.last_tx_ms)
    yield from h.wait_ms(2500 if fast else 1500)
    h.alive = True
    run.mark("host_back")
    yield from h.wait_ms(30)
    st = h.status
    run.event("status_after_return", state=hl.STATE_NAMES[st["state"]],
              reason=hl.REASON_NAMES[st["reason"]])
    if st["state"] != ST_FAULT or st["fault_phase"] != PH_BRAKED:
        raise RigError("watchdog has not latched in BRAKED")
    yield from h.cmd(hl.CMD_MOVE_JOINT, hl.p_move_joint(HOME_Q, 1.0), expect=2,
                     label="move_while_faulted")
    if fast:
        return
    run.mark("reset")
    yield from h.cmd(hl.CMD_ARM, hl.p_arm(2), label="explicit_reset")
    yield from h.wait_state(ST_IDLE, 100, "IDLE after reset")
    yield from h.cmd(hl.CMD_ARM, hl.p_arm(1), label="rearm")
    yield from h.wait_state(ST_ARMED, 100, "ARMED after reset")
    yield from h.cmd(hl.CMD_HOME, label="rehome")
    yield from h.wait_state(ST_RUN, 10000, "RUN after re-homing")
    run.mark("recovered")
    yield from h.wait_ms(100)


def script_host_loss(h: Host, run: Run):
    yield from host_loss_move(h, run)


def script_host_loss_fast(h: Host, run: Run):
    yield from host_loss_move(h, run, fast=True)


def full_reach(estop):
    def script(h: Host, run: Run):
        yield from preamble(h, run, 1, PAYLOAD_KG)
        run.mark("move_start")
        yield from h.cmd(hl.CMD_MOVE_JOINT, hl.p_move_joint(np.zeros(4), 1.0), label="full_reach")
        yield from h.wait_idle()
        yield from h.wait_ms(300)
        if estop:
            run.estop = True
            run.mark("estop")
        else:
            run.drive_fault = True
            run.mark("drive_fault")
        yield from h.wait_ms(2500)
    return script


def script_estop(h: Host, run: Run):
    yield from preamble(h, run, 1, PAYLOAD_KG)
    run.mark("move_start")
    yield from h.cmd(hl.CMD_MOVE_JOINT, hl.p_move_joint(far_target(), FAR_DURATION_S), label="far_move")
    yield from h.wait_ms(EVENT_AFTER_MS)
    run.estop = True
    run.mark("estop")
    yield from h.wait_ms(300)
    yield from h.cmd(hl.CMD_ARM, hl.p_arm(2), label="reset_with_estop_open")
    yield from h.wait_ms(700)
    run.mark("end")


def script_joint_limit(h: Host, run: Run):
    yield from preamble(h, run, 1, PAYLOAD_KG)
    hi = run.fw.pos_max
    bad = HOME_Q.copy()
    bad[3] = hi[3] + 0.05              # 0.05 rad past the soft limit [ASSUMED]
    yield from h.cmd(hl.CMD_MOVE_JOINT, hl.p_move_joint(bad, 1.0), expect=3, label="move_joint_past_limit")
    pose_bad = kin.fk(bad)
    yield from h.cmd(hl.CMD_MOVE_POSE, hl.p_move_pose(pose_bad, bad, 1.0), expect=3,
                     label="move_pose_past_limit")
    if h.st() != ST_RUN:
        raise RigError("state changed after rejected moves")
    near = HOME_Q.copy()
    near[3] = hi[3] - 0.04             # 0.04 rad inside the soft limit [ASSUMED]
    yield from h.cmd(hl.CMD_MOVE_JOINT, hl.p_move_joint(near, 1.0), label="move_near_limit")
    yield from h.wait_idle()
    yield from h.wait_ms(100)
    run.mark("push_start")
    t0 = h.k
    while h.st() != ST_FAULT and h.k - t0 < 2000:
        run.dist[3] = LIMIT_PUSH_NM * min(1.0, (h.k - t0) / LIMIT_PUSH_RAMP_MS)
        yield
    yield from h.wait_ms(20)           # the external push stops 20 ms after the fault [ASSUMED]
    run.dist[:] = 0.0
    run.mark("push_end")
    yield from h.wait_ms(2500)
    run.mark("end")


# ---- case evaluation --------------------------------------------------------
def base_checks(run: Run):
    c = dict(script_ok=run.host.error is None and run.host.deframer.errors == 0,
             mujoco_warnings=run.mj_warnings,
             host_rx_errors=run.host.deframer.errors)
    if run.host.error:
        c["script_error"] = run.host.error
    return c


def eval_cycle(run: Run, rms_gate: float):
    out = base_checks(run)
    out.update(run.torque_stats())
    states = run.col("state")
    out["fault_free"] = bool(np.all(states != ST_FAULT))
    out["final_state"] = hl.STATE_NAMES[int(states[-1])]
    if "cycle_end" in run.marks:
        out["tracking"] = run.tracking("cycle_start", "cycle_end")
        out["rms_gate_mm"] = rms_gate
    out["pass"] = bool(out["script_ok"] and out["fault_free"] and out["final_state"] == "RUN" and
                       out["torque_within_limit"] and out["mujoco_warnings"] == 0 and
                       "tracking" in out and out["tracking"]["tool_rms_mm"] <= rms_gate)
    return out


def eval_host_loss(run: Run):
    out = eval_fault_case(run, "last_host_frame", RSN_HOST_LOSS)
    t = run.col("t_ms")
    m = run.marks
    fast = run.name == "host_loss_fast"
    outage_events = [(event["what"], event["t_ms"]) for event in run.events
                     if event["what"] in ("host_loss", "host_back")]
    expected_outage_ms = 2500 if fast else 1500
    out["host_silence_ms"] = None
    out["host_silence_ok"] = False
    if [what for what, _ in outage_events] == ["host_loss", "host_back"]:
        loss_ms, back_ms = (tick for _, tick in outage_events)
        out["host_silence_ms"] = back_ms - loss_ms
        out["host_silence_ok"] = out["host_silence_ms"] == expected_outage_ms
        hold = (t >= back_ms - 500) & (t < back_ms)
        q = run.cols("q")[hold]
        out["hold_window_samples"] = len(q)
        if len(q) == 500:
            out["hold_max_speed_rad_s"] = float(np.max(np.abs(run.cols("qd")[hold])))
            out["hold_drift_mrad"] = float(np.max(np.abs(q - q[0])) * 1e3)
        out["tracking_pre_event"] = run.tracking("move_start", "host_loss")
    fault = t == out["fault_ms"]
    out["trip_velocity_fraction"] = (float(np.max(np.abs(run.cols("qd")[fault]) / run.fw.vel_max))
                                     if np.any(fault) else None)
    out["pass"] = bool(
        out["pass"] and 150 < out["reaction_ms"] <= 152 and out["host_silence_ok"] and
        out["hold_window_samples"] == 500 and
        out["hold_max_speed_rad_s"] <= REST_VEL and out["hold_drift_mrad"] <= HOLD_DRIFT_RAD * 1e3 and
        (out["trip_velocity_fraction"] >= FAST_MIN_FRACTION if fast else
         out["final_state"] == "RUN" and "recovered" in m))
    return out


def eval_fault_case(run: Run, event_key: str, reason: int):
    out = base_checks(run)
    out.update(run.torque_stats())
    t = run.col("t_ms")
    st, rsn = run.col("state"), run.col("reason")
    tau, app = run.cols("tau_cmd"), run.cols("tau_applied")
    m = run.marks
    t_ev = m.get(event_key)
    t_fault = run.first_tick(st == ST_FAULT)
    out["event_ms"], out["fault_ms"] = t_ev, t_fault
    ok = False
    if t_fault is not None:
        after = t >= t_fault
        latched = after & (t < m["reset"]) if "reset" in m else after
        phase = run.col("fault_phase")
        release = run.col("brake_release")
        engaged = run.col("brake_engaged")
        final_q, final_qd = run.plant.data.qpos, run.plant.data.qvel
        out["final_integration_sample"] = dict(t_ms=run.k, q_rad=final_q.tolist(),
                                               qd_rad_s=final_qd.tolist())
        post_q = np.vstack((run.cols("q")[after], final_q))
        post_qd = np.vstack((run.cols("qd")[after], final_qd))
        limits = run.plant.model.jnt_range
        out["min_hardware_clearance_rad"] = float(np.min(np.minimum(post_q - limits[:, 0],
                                                                     limits[:, 1] - post_q)))
        out["post_fault_vel_fraction_by_joint"] = np.max(np.abs(post_qd) / run.fw.vel_max, axis=0).tolist()
        out["post_fault_peak_velocity_fraction"] = max(out["post_fault_vel_fraction_by_joint"])
        out["motion_gate"] = (bool(np.isfinite(post_q).all() and np.isfinite(post_qd).all()) and
                              out["min_hardware_clearance_rad"] >= 0.0 and
                              out["post_fault_peak_velocity_fraction"] <= 1.0)
        post_t = np.append(t[after].astype(int), run.k)
        for key, bad_joints in (("first_range_exit_ms", (post_q < limits[:, 0]) | (post_q > limits[:, 1])),
                                ("first_overspeed_ms", np.abs(post_qd) > run.fw.vel_max)):
            violations = post_t[np.any(bad_joints, axis=1)]
            out[key] = int(violations[0]) if len(violations) else None
        out["fault_reason"] = hl.REASON_NAMES[int(rsn[t == t_fault][0])]
        out["cmd_torque_zero_from_fault_tick"] = bool(np.all(tau[latched] == 0.0))
        out["applied_torque_zero_from_fault_tick"] = bool(np.all(app[latched] == 0.0))
        out["fault_latched"] = bool(np.any(latched) and np.all(st[latched] == ST_FAULT))
        out["reaction_ms"] = None if t_ev is None else t_fault - t_ev
        phase_entries = latched & np.r_[True, phase[1:] != phase[:-1]]
        out["phase_timeline"] = {PHASE_NAMES[int(ph)]: int(ms) for ms, ph in
                                 zip(t[phase_entries], phase[phase_entries])}
        out["q_at_fault"] = [float(v) for v in run.cols("q")[t == t_fault][0]]
        fitted = run.brakes.fitted
        command_at = run.first_tick(latched & (release == 0))
        brake_at = run.first_tick(latched & (engaged == fitted)) if fitted else None
        out["brake_command_ms"], out["brake_engaged_ms"] = command_at, brake_at
        delay_ok = not fitted or (command_at is not None and brake_at == command_at + run.fw.engage_ms
                                   and np.all(engaged[latched & (t >= brake_at)] == fitted))
        out["brake_delay_ok"] = bool(delay_ok)
        ok = (out["fault_reason"] == hl.REASON_NAMES[reason] and out["fault_latched"] and
              delay_ok and (out["motion_gate"] or not fitted))
        timeline = out["phase_timeline"]
        if event_key == "estop":
            ok = (ok and out["reaction_ms"] == 0 and out["cmd_torque_zero_from_fault_tick"] and
                  out["applied_torque_zero_from_fault_tick"] and command_at == t_fault and
                  list(timeline) == ["OFF"])
        else:
            off = latched & (phase == PH_BRAKED)
            ok = (ok and list(timeline) == ["STOP", "HOLD", "POWERDOWN", "BRAKED"] and
                  timeline["BRAKED"] - timeline["POWERDOWN"] == run.fw.engage_ms + run.fw.ramp_ms and
                  timeline["POWERDOWN"] == command_at and np.all(tau[off] == 0.0) and
                  np.all(app[off & (t > timeline["BRAKED"])] == 0.0))
        if run.name.startswith("full_reach"):
            out["fault_payload_kg"] = float(run.col("plant_payload_kg")[t == t_fault][0])
            out["fault_reach_m"] = float(np.hypot(run.col("tool_x")[t == t_fault][0],
                                                  run.col("tool_y")[t == t_fault][0]))
            ok = (ok and out["reaction_ms"] == 0 and out["fault_payload_kg"] == PAYLOAD_KG and
                  abs(out["fault_reach_m"] - sum(arm_model.LENGTHS)) <= 1e-4 and
                  np.max(np.abs(run.cols("qd")[t == t_fault])) <= REST_VEL)
    out["final_state"] = hl.STATE_NAMES[int(st[-1])]
    if event_key == "push_start" and t_fault is not None:
        j = 3
        out["wrist_soft_max_rad"] = float(run.fw.pos_max[j])
        ok = ok and out["q_at_fault"][j] > run.fw.pos_max[j]
        nacks = [e for e in run.events if e["what"].startswith("ack move_") and "past_limit" in e["what"]]
        out["limit_nacks"] = [e["code"] for e in nacks]
        ok = ok and out["limit_nacks"] == ["JOINT_LIMIT", "JOINT_LIMIT"]
    out["pass"] = bool(ok and out["script_ok"] and out["torque_within_limit"] and
                       out["mujoco_warnings"] == 0)
    return out


# ---- main -------------------------------------------------------------------
def execute(fw, name, script, mass_scale=1.0, brake_mask=mechanics.LOAD_BRAKES):
    r = Run(fw, name, script, mass_scale, brake_mask=brake_mask).run()
    r.save_csv()
    return r


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--only", default="")
    args = ap.parse_args()
    LOG_DIR.mkdir(parents=True, exist_ok=True)
    fw = Firmware(LIB_PATH)
    summary = dict(library=LIB_PATH.name, library_sha16=sha16(LIB_PATH),
                   model_xml_sha16=sha16(MODEL_XML), mujoco=mujoco.__version__,
                   plant_payload_check_max_abs=plant_payload_check(),
                   hardware_stops=check_hardware_stops(), cases={})
    stops_pass = sum(stop["pass_check"] for stop in summary["hardware_stops"])
    print(f"[FIL] {stops_pass}/{len(summary['hardware_stops'])} hardware end-stop checks passed [COMPUTED]")
    print(f"[FIL] lib {LIB_PATH.name} sha16={summary['library_sha16']} mujoco {mujoco.__version__} [COMPUTED]")
    print(f"[FIL] plant runtime-payload vs compiled-payload max |dM|,|dbias| = "
          f"{summary['plant_payload_check_max_abs']:.3e} [COMPUTED]")
    cases = summary["cases"]
    want = set(args.only.split(",")) if args.only else None

    def on(name):
        return want is None or name in want

    if on("pick_place"):
        ct = execute(fw, "pick_place_ct", make_pick_place(1))
        pd = execute(fw, "pick_place_pd", make_pick_place(0))
        cases["pick_place"] = dict(ct=eval_cycle(ct, RMS_NOMINAL_MM), pd=eval_cycle(pd, RMS_NOMINAL_MM),
                                   events_ct=ct.events)
        cases["pick_place"]["pass"] = cases["pick_place"]["ct"]["pass"] and cases["pick_place"]["pd"]["pass"]
    if on("joint_limit"):
        r = execute(fw, "joint_limit", script_joint_limit)
        cases["joint_limit"] = eval_fault_case(r, "push_start", RSN_JOINT_LIMIT)
        cases["joint_limit"]["events"] = r.events
    if on("host_loss"):
        r = execute(fw, "host_loss", script_host_loss)
        cases["host_loss"] = eval_host_loss(r)
        cases["host_loss"]["events"] = r.events
    if on("estop"):
        r = execute(fw, "estop", script_estop)
        cases["estop"] = eval_fault_case(r, "estop", RSN_ESTOP)
        cases["estop"]["events"] = r.events
    if on("mass_error"):
        sub = {}
        for mode, tag in ((1, "ct"), (0, "pd")):
            for s in (0.8, 1.2):
                key = f"{tag}_x{s:.1f}"
                r = execute(fw, f"mass_error_{key}", make_pick_place(mode), mass_scale=s)
                sub[key] = eval_cycle(r, RMS_MASS_ERR_MM)
        sub["pass"] = all(v["pass"] for v in sub.values())
        cases["mass_error"] = sub
    for name, script, event, reason, fitted in (
        ("full_reach_fault", full_reach(False), "drive_fault", RSN_DRIVE_FAULT, True),
        ("full_reach_estop_braked", full_reach(True), "estop", RSN_ESTOP, True),
        ("full_reach_estop_unbraked", full_reach(True), "estop", RSN_ESTOP, False),
        ("host_loss_fast", script_host_loss_fast, "last_host_frame", RSN_HOST_LOSS, True),
    ):
        if on(name):
            run = execute(fw, name, script, brake_mask=mechanics.LOAD_BRAKES if fitted else 0)
            cases[name] = (eval_host_loss(run) if reason == RSN_HOST_LOSS else
                           eval_fault_case(run, event, reason))
            cases[name]["events"] = run.events
    inherited = ("pick_place", "joint_limit", "host_loss", "estop", "mass_error")
    if want is not None and want - cases.keys():
        ap.error(f"unknown cases: {sorted(want - cases.keys())}")
    for tag, names in (("inherited", [name for name in inherited if name in cases]),
                       ("new", [name for name in cases if name not in inherited])):
        if names:
            passed = sum(cases[name]["pass"] for name in names)
            print(f"[FIL] {passed}/{len(names)} {tag} cases passed [COMPUTED]")

    n_pass = sum(1 for c in cases.values() if c["pass"])
    summary["fil_pass"] = f"{n_pass}/{len(cases)}"
    (LOG_DIR / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")

    print("\n[FIL] case               result  detail")
    for name, c in cases.items():
        if name in ("pick_place", "mass_error"):
            for k, v in c.items():
                if isinstance(v, dict) and "tracking" in v:
                    tr = v["tracking"]
                    print(f"[FIL]   {name}.{k:10s} {'PASS' if v['pass'] else 'FAIL'}  "
                          f"tool RMS {tr['tool_rms_mm']:.4f} mm peak {tr['tool_peak_mm']:.4f} mm, "
                          f"joint RMS mrad {[round(x, 4) for x in tr['joint_rms_mrad']]}, "
                          f"max |tau|/lim {v['max_torque_fraction']:.3f}, sat {v['saturated_samples']} [COMPUTED]")
                elif isinstance(v, dict):
                    print(f"[FIL]   {name}.{k:10s} {'PASS' if v['pass'] else 'FAIL'}  {v.get('script_error', '')}")
        else:
            status = "PASS" if c["pass"] else "FAIL"
            if name == "full_reach_estop_unbraked" and c["pass"]:
                status = "DIAGNOSTIC"
            print(f"[FIL]   {name:26s} {status}  {c.get('fault_reason')}, "
                  f"reaction {c.get('reaction_ms')} ms, peak cap ratio "
                  f"{c.get('post_fault_peak_velocity_fraction', float('nan')):.6f}, "
                  f"min hardware clearance {c.get('min_hardware_clearance_rad', float('nan')):.6f} rad, "
                  f"motion gate {c.get('motion_gate')}, phases {c.get('phase_timeline')} [COMPUTED] "
                  f"{c.get('script_error', '')}")
    print(f"\n[FIL] {summary['fil_pass']} cases passed [COMPUTED]")
    return 0 if (n_pass == len(cases) and stops_pass == len(summary["hardware_stops"]) and
                 summary["plant_payload_check_max_abs"] <= 1e-12) else 1


if __name__ == "__main__":
    sys.exit(main())
