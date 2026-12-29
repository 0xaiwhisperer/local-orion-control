#!/usr/bin/env python3
"""Orion live-control bridge.

Runs on the Pi. Talks to the STS3215 servo bus over the USB adapter and exposes
a WebSocket (JSON) for the dashboard. It also serves the dashboard's static
files, so the dashboard opens at http://orion.local:8765/ from any device.

Standard library + pyserial only. Joint IDs, directions and limits come from
Orion's own hardware/profiles/v2-joints.json, so the bridge never commands a
joint outside the range the Orion runtime allows.

Safety rules the bridge enforces regardless of what the dashboard sends:
  * targets are clamped to the profile limits
  * every joint moves toward its target at no more than max_velocity rad/s
  * enabling torque first sets the goal to the measured position (no jump)
  * E-STOP disables torque on every servo immediately
  * if the dashboard that holds control disconnects, the arm holds position
"""

import argparse
import asyncio
import base64
import hashlib
import json
import math
import mimetypes
import os
import struct
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from leds import LedStrip  # noqa: E402

try:
    import serial  # pyserial
    from serial.tools import list_ports
except ImportError:  # sim mode still works without it
    serial = None

TWO_PI = 2 * math.pi
REST_RAW = 2047
COUNTS = 4096
STARTUP_MARGIN_COUNTS = 20  # same tolerance oriond accepts for readings just outside the profile range

# STS3215 control table
ADDR_MODEL = 3
ADDR_ID = 5
ADDR_LOCK = 55          # 0 = EEPROM writable, 1 = locked
ADDR_OFFSET = 31        # homing offset (2 bytes, sign-magnitude, sign bit 11); present = encoder - offset
ADDR_MIN_LIMIT = 9      # min position limit (2 bytes); the motor refuses goals below it
ADDR_MAX_LIMIT = 11     # max position limit (2 bytes); never write min == max == 0 (that is wheel mode)
CAL_FILE = Path(__file__).resolve().parent / "calibration.json"
RANGE_MARGIN_COUNTS = 17  # ~1.5 deg kept clear of each recorded end stop
MIN_RANGE_COUNTS = 100    # ~9 deg: a sweep smaller than this is treated as "not moved"
STS3215_MODEL = 777
ADDR_TORQUE = 40
ADDR_ACC = 41
ADDR_GOAL = 42          # goal pos (2) + goal time (2) + goal speed (2)
ADDR_PRESENT = 56       # pos(2) speed(2) load(2) volt(1) temp(1) ...
PRESENT_LEN = 15        # 56..70 -> includes moving (66) and current (69)

INSTR_PING, INSTR_READ, INSTR_WRITE, INSTR_SYNC_WRITE = 0x01, 0x02, 0x03, 0x83

DEFAULT_PROFILE = {
    "base_yaw_joint": {"servo_id": 1, "direction": 1, "min_radians": -1.4879613642490719, "max_radians": 1.4910293258248433},
    "shoulder_pitch_joint": {"servo_id": 2, "direction": 1, "min_radians": 0.0, "max_radians": 1.8100973297050567},
    "elbow_pitch_joint": {"servo_id": 3, "direction": 1, "min_radians": -2.45283527982914, "max_radians": 0.18714565612204836},
    "head_pitch_joint": {"servo_id": 4, "direction": 1, "min_radians": -0.8912428377615575, "max_radians": 1.1259418983080607},
    "head_roll_joint": {"servo_id": 5, "direction": 1, "min_radians": -1.7640779060684875, "max_radians": 1.6260196351587795},
}


def sign_mag(value, bit):
    return -(value & ((1 << bit) - 1)) if value & (1 << bit) else value


def encode_offset(offset):
    return abs(offset) | (1 << 11 if offset < 0 else 0)


def rest_offset(present, old_offset, target_raw=REST_RAW):
    """Same maths as Orion's runtime/src/devices/sts3215/setup.rs: the offset that makes
    the current encoder position read target_raw (2047 = rest)."""
    encoder = (present + old_offset) % COUNTS
    offset = (encoder - target_raw + 2048) % COUNTS - 2048
    return 2047 if offset == -2048 else offset


# Poses you can calibrate in. Angles are in Orion's own joint frame (rest = all 0), so every
# library pose and motion stays valid whichever one you calibrate with.
CAL_POSES = {
    "rest": {"label": "folded rest pose", "angles": {}},
    "upright": {"label": "upright pose (arm straight up, facing forward, head level)",
                "angles": {"base_yaw_joint": 0.0, "shoulder_pitch_joint": math.radians(91.5),
                           "elbow_pitch_joint": math.radians(-131.5), "head_pitch_joint": math.radians(-5.0),
                           "head_roll_joint": 0.0}},
}


def log(*a):
    print(time.strftime("%H:%M:%S"), *a, flush=True)


# --------------------------------------------------------------------------- bus
class ServoBus:
    """Minimal Feetech SCS/STS protocol over pyserial."""

    def __init__(self, port, baud):
        self.port_req, self.baud = port, baud
        self.ser = None
        self.port = None

    def open(self):
        port = self.port_req
        if port == "auto":
            cands = [p for p in list_ports.comports() if (p.vid, p.pid) in ((0x1A86, 0x55D3), (0x1A86, 0x7523), (0x1A86, 0x55D4))]
            cands += [p for p in list_ports.comports() if p not in cands and ("ACM" in p.device or "USB" in p.device)]
            if not cands:
                raise IOError("no USB servo adapter found")
            port = cands[0].device
        self.ser = serial.Serial(port, self.baud, timeout=0.012, exclusive=True)
        self.port = port

    def close(self):
        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass
        self.ser = None

    def _packet(self, sid, instr, params):
        body = [sid, len(params) + 2, instr] + list(params)
        return bytes([0xFF, 0xFF] + body + [(~sum(body)) & 0xFF])

    def _reply(self, sid, n):
        r = self.ser.read(6 + n)
        if len(r) < 6 + n or r[0] != 0xFF or r[1] != 0xFF or r[2] != sid:
            return None
        if ((~sum(r[2:-1])) & 0xFF) != r[-1]:
            return None
        return r[5:5 + n]

    def ping(self, sid):
        return self.probe(sid) == "ok"

    def _flush(self):
        # USB serial can deliver the tail of an earlier reply late; drain it so it
        # isn't mistaken for an answer to the next ping
        time.sleep(0.002)
        self.ser.reset_input_buffer()
        n = self.ser.in_waiting
        if n:
            self.ser.read(n)

    def probe(self, sid):
        """Ping and classify: 'ok', 'garbled' (bytes but no valid packet: likely two motors on this ID) or None."""
        self._flush()
        self.ser.write(self._packet(sid, INSTR_PING, []))
        r = self.ser.read(6)
        time.sleep(0.003)
        r += self.ser.read(self.ser.in_waiting or 0)
        if not r:
            return None
        # look for a valid status packet from this ID anywhere in what arrived
        for i in range(len(r) - 5):
            p = r[i:i + 6]
            if p[0] == 0xFF and p[1] == 0xFF and p[2] == sid and p[3] == 2 and ((~sum(p[2:5])) & 0xFF) == p[5]:
                return "ok"
        # a clean packet from a different ID is a stale reply, not this ID
        for i in range(len(r) - 5):
            p = r[i:i + 6]
            if p[0] == 0xFF and p[1] == 0xFF and p[3] == 2 and ((~sum(p[2:5])) & 0xFF) == p[5]:
                return None
        return "garbled"

    def read(self, sid, addr, n):
        self.ser.reset_input_buffer()
        self.ser.write(self._packet(sid, INSTR_READ, [addr, n]))
        return self._reply(sid, n)

    def read_patient(self, sid, addr, n, attempts=5):
        """For setup work (IDs, offsets): a motor can be slow to answer right after an
        EEPROM write, so wait longer and retry instead of giving up after one 12 ms try."""
        old = self.ser.timeout
        self.ser.timeout = 0.05
        try:
            for i in range(attempts):
                self._flush()
                self.ser.write(self._packet(sid, INSTR_READ, [addr, n]))
                d = self._reply(sid, n)
                if d is not None:
                    return d
                time.sleep(0.01 * (i + 1))
            return None
        finally:
            self.ser.timeout = old

    def write(self, sid, addr, data):
        self.ser.reset_input_buffer()
        self.ser.write(self._packet(sid, INSTR_WRITE, [addr] + list(data)))
        return self._reply(sid, 0) is not None

    def write_noreply(self, sid, addr, data):
        self.ser.reset_input_buffer()
        self.ser.write(self._packet(sid, INSTR_WRITE, [addr] + list(data)))
        time.sleep(0.03)
        self.ser.reset_input_buffer()

    def sync_write(self, addr, per_id):
        if not per_id:
            return
        n = len(next(iter(per_id.values())))
        params = [addr, n]
        for sid, data in per_id.items():
            params += [sid] + list(data)
        self.ser.write(self._packet(0xFE, INSTR_SYNC_WRITE, params))


class SimBus:
    """Fake servos for testing the dashboard without hardware."""

    def __init__(self, ids):
        self.port = "simulated"
        self.state = {i: {"raw": REST_RAW, "goal": REST_RAW, "torque": 0, "offset": 0, ADDR_MIN_LIMIT: 0, ADDR_MAX_LIMIT: COUNTS - 1} for i in ids}
        self.last = time.monotonic()

    def open(self):
        pass

    def close(self):
        pass

    def _step(self):
        now = time.monotonic()
        dt, self.last = now - self.last, now
        for s in self.state.values():
            if s["torque"]:
                d = s["goal"] - s["raw"]
                s["raw"] += max(-3000 * dt, min(3000 * dt, d))

    def ping(self, sid):
        return sid in self.state

    def probe(self, sid):
        return "ok" if sid in self.state else None

    def read_patient(self, sid, addr, n, attempts=5):
        return self.read(sid, addr, n)

    def write_noreply(self, sid, addr, data):
        if sid in self.state and addr == ADDR_ID:
            self.state[data[0]] = self.state.pop(sid)
        elif sid in self.state and addr == ADDR_OFFSET:
            self.state[sid]["offset"] = data[0] | data[1] << 8
        elif sid in self.state and addr in (ADDR_MIN_LIMIT, ADDR_MAX_LIMIT):
            self.state[sid][addr] = data[0] | data[1] << 8
        else:
            self.write(sid, addr, data)

    def read(self, sid, addr, n):
        self._step()
        s = self.state.get(sid)
        if not s:
            return None
        if addr == ADDR_MODEL:
            return bytes([777 & 0xFF, 777 >> 8])
        if addr == ADDR_OFFSET:
            return bytes([s["offset"] & 0xFF, s["offset"] >> 8])
        if addr in (ADDR_MIN_LIMIT, ADDR_MAX_LIMIT):
            return bytes([s[addr] & 0xFF, s[addr] >> 8])
        if addr == ADDR_PRESENT:
            raw = int(round(s["raw"] - sign_mag(s["offset"], 11))) % COUNTS
            load = int(abs(s["goal"] - s["raw"]) * 2) if s["torque"] else 0
            return bytes([raw & 0xFF, raw >> 8, 0, 0, load & 0xFF, (load >> 8) & 3, 82, 31 + (load // 40), 0, 0, int(abs(s["goal"] - raw) > 4), 0, 0, 20, 0])
        return bytes(n)

    def write(self, sid, addr, data):
        if sid in self.state and addr == ADDR_TORQUE:
            self.state[sid]["torque"] = data[0]
        return sid in self.state

    def sync_write(self, addr, per_id):
        if addr == ADDR_GOAL:
            for sid, d in per_id.items():
                if sid in self.state:
                    self.state[sid]["goal"] = d[0] | d[1] << 8


# ------------------------------------------------------------------------ robot
class Joint:
    def __init__(self, name, cfg):
        self.name = name
        self.id = int(cfg["servo_id"])
        self.profile_dir = self.dir = int(cfg.get("direction", 1)) or 1
        self.urdf_min = self.min = float(cfg["min_radians"])
        self.urdf_max = self.max = float(cfg["max_radians"])
        self.home = 0.0          # joint angle (rad) the motor reads as 2047; Orion's own convention is 0 = rest
        self.range_raw = None    # (lo, hi) raw counts recorded by the range sweep
        self.hold_until = 0.0    # ignore dashboard targets until then (after a direction flip)
        self.raw = None
        self.online = False
        self.torque = False
        self.pos = None       # measured rad
        self.cmd = None       # rate-limited command rad (what we write)
        self.target = None    # where the dashboard wants to go
        self.vel = 0.0
        self.load = 0.0
        self.volt = 0.0
        self.temp = 0
        self.current = 0
        self.moving = False
        self.errors = 0
        self.status = 0          # servo error flags (reg 65): 1 volt, 2 sensor, 4 temp, 8 current, 16 angle, 32 overload

    def to_raw(self, rad):
        return int(round(REST_RAW + (rad - self.home) * self.dir * COUNTS / TWO_PI))

    def apply_cal(self, home=None, range_raw=None):
        if home is not None:
            self.home = float(home)
        self.range_raw = tuple(range_raw) if range_raw else None
        if self.range_raw:
            lo, hi = self.range_raw
            a = self.from_raw(lo + RANGE_MARGIN_COUNTS)
            b = self.from_raw(hi - RANGE_MARGIN_COUNTS)
            self.min, self.max = min(a, b), max(a, b)
        else:
            self.min, self.max = self.urdf_min, self.urdf_max

    def cal_dict(self):
        return {"id": self.id, "home": self.home, "range_raw": list(self.range_raw) if self.range_raw else None,
                "reversed": self.dir != self.profile_dir}

    def from_raw(self, raw):
        return self.home + (raw - REST_RAW) * self.dir * TWO_PI / COUNTS

    def clamp(self, rad):
        return max(self.min, min(self.max, rad))

    def describe(self):
        return {"id": self.id, "min": self.min, "max": self.max, "online": self.online,
                "urdfMin": self.urdf_min, "urdfMax": self.urdf_max, "home": self.home,
                "calibrated": self.range_raw is not None, "reversed": self.dir != self.profile_dir}

    def snapshot(self):
        return {
            "online": self.online, "torque": self.torque, "pos": self.pos, "cmd": self.cmd,
            "target": self.target, "vel": round(self.vel, 4), "load": round(self.load, 1),
            "volt": self.volt, "temp": self.temp, "current": self.current, "moving": self.moving,
            "status": self.status,
        }


class Robot:
    def __init__(self, args):
        self.args = args
        self.max_vel = args.max_velocity
        self.joints = {n: Joint(n, c) for n, c in load_profile(args.profile).items()}
        self.by_id = {j.id: j for j in self.joints.values()}
        self.bus = SimBus([1, 2, 3, 4, 5] if args.sim_ids is None else args.sim_ids) if args.sim else ServoBus(args.port, args.baud)
        self.connected = False
        self.status = "starting"
        self.loop_hz = 0.0
        self.last_scan = 0.0
        self.recording = None    # {joint name: [lo, hi]} while a range sweep is running
        self.load_cal()

    def load_cal(self):
        try:
            data = json.loads(CAL_FILE.read_text())["joints"]
        except FileNotFoundError:
            return
        except Exception as e:
            log("calibration file unreadable, using URDF limits:", e)
            return
        for n, c in data.items():
            j = self.joints.get(n)
            if j and int(c.get("id", j.id)) == j.id:
                j.dir = -j.profile_dir if c.get("reversed") else j.profile_dir
                j.apply_cal(c.get("home", 0.0), c.get("range_raw"))
        log("calibration:", {n: (round(math.degrees(j.min)), round(math.degrees(j.max))) for n, j in self.joints.items() if j.range_raw})

    def save_cal(self):
        tmp = CAL_FILE.with_suffix(".tmp")
        tmp.write_text(json.dumps({"version": 1, "joints": {n: j.cal_dict() for n, j in self.joints.items()}}, indent=2))
        tmp.replace(CAL_FILE)

    # all bus access happens in this one thread (run_in_executor with 1 worker)
    def connect(self):
        try:
            self.bus.close()
            self.bus.open()
            self.connected = True
            self.scan()
            self.status = f"connected on {self.bus.port}"
            log(self.status, "online:", [j.name for j in self.joints.values() if j.online])
        except Exception as e:
            self.connected = False
            self.status = f"servo bus unavailable: {e}"
            for j in self.joints.values():
                j.online = False

    def scan(self):
        self.last_scan = time.monotonic()
        for j in self.joints.values():
            was = j.online
            j.online = self.bus.ping(j.id)
            if j.online and not was:
                d = self.bus.read(j.id, ADDR_TORQUE, 1)
                j.torque = bool(d and d[0])
                j.pos = j.cmd = j.target = None
                self.read_one(j)
                j.cmd = j.target = j.pos

    def read_one(self, j):
        d = self.bus.read(j.id, ADDR_PRESENT, PRESENT_LEN)
        if d is None:
            j.errors += 1
            if j.errors > 8:
                j.online = False
            return
        j.errors = 0
        raw = d[0] | d[1] << 8
        j.raw = raw
        if self.recording is not None and j.name in self.recording:
            r = self.recording[j.name]
            r[0] = raw if r[0] is None else min(r[0], raw)
            r[1] = raw if r[1] is None else max(r[1], raw)
        j.pos = j.from_raw(raw)
        j.vel = sign_mag(d[2] | d[3] << 8, 15) * j.dir * TWO_PI / COUNTS
        j.load = sign_mag(d[4] | d[5] << 8, 10) / 10.0  # percent of max torque
        j.volt = d[6] / 10.0
        j.temp = d[7]
        j.moving = bool(d[10])
        status = d[9]
        if status & 32 and not j.status & 32 and j.torque:
            # the motor pushed >80% for 2 s and dropped to 20% power; stop asking it to push
            log(f"OVERLOAD: {j.name} (ID {j.id}) tripped its overload protection at {math.degrees(j.pos):.1f}° "
                f"(goal {math.degrees(j.cmd or 0):.1f}°). It now only pushes at 20% until torque is cycled.")
            j.target = j.cmd = j.pos
        j.status = status
        j.current = sign_mag(d[13] | d[14] << 8, 15) * 6.5  # mA
        if j.cmd is None:
            j.cmd = j.target = j.pos

    def tick(self, dt):
        """One control step: rate-limit command toward target, write, read back."""
        if not self.connected:
            return
        try:
            goals = {}
            step = self.max_vel * dt
            for j in self.joints.values():
                if not (j.online and j.torque and j.target is not None and j.cmd is not None):
                    continue
                # target is always inside limits; cmd may start up to the startup margin outside
                # and walks in at the speed limit instead of snapping
                d = j.target - j.cmd
                j.cmd = j.cmd + max(-step, min(step, d))
                raw = j.to_raw(j.cmd)
                goals[j.id] = bytes([raw & 0xFF, raw >> 8, 0, 0, 0, 0])
            self.bus.sync_write(ADDR_GOAL, goals)
            for j in self.joints.values():
                if j.online:
                    self.read_one(j)
            if time.monotonic() < getattr(self, "trace_until", 0):
                self._trace_n = getattr(self, "_trace_n", 0) + 1
                if self._trace_n % 3 == 0:
                    j = self.joints["shoulder_pitch_joint"]
                    log(f"TRACE shoulder raw {j.raw} pos {math.degrees(j.pos or 0):.1f} cmd {math.degrees(j.cmd or 0):.1f} "
                        f"target {math.degrees(j.target or 0):.1f} goal_raw {j.to_raw(j.cmd) if j.cmd is not None else None} "
                        f"load {j.load} status {j.status} torque {j.torque}")
            if time.monotonic() - self.last_scan > 2.0:
                self.scan()
        except Exception as e:  # adapter unplugged, etc.
            log("bus error:", e)
            self.connected = False
            self.status = f"servo bus lost: {e}"
            for j in self.joints.values():
                j.online = False
                j.torque = False

    def set_torque(self, names, on):
        """Returns a list of warnings for joints that were refused."""
        refused = []
        if on and self.recording is not None:
            return ["Range recording is running: finish or cancel it before turning torque on."]
        margin = STARTUP_MARGIN_COUNTS * TWO_PI / COUNTS
        for n in names:
            j = self.joints.get(n)
            if not (j and j.online):
                continue
            if on and n in faulty_motors():
                refused.append(f"{n} (ID {j.id}) is marked faulty (its motor drives backwards against its sensor and runs "
                               f"into the end stop). Torque stays off. After replacing it, delete {FAULTY_FILE.name}.")
                continue
            if on:
                self.read_one(j)
                if j.pos is None or j.pos < j.min - margin or j.pos > j.max + margin:
                    # like oriond: never power a joint that sits outside its range (misfold, wrong ID or wrong zero)
                    refused.append(f"{n} (ID {j.id}) reads {math.degrees(j.pos or 0):.1f}°, outside "
                                   f"{math.degrees(j.min):.0f}°…{math.degrees(j.max):.0f}°: torque refused. "
                                   "Move it into range by hand, or check its ID/zero.")
                    continue
                # hold exactly where the arm is now. Never resume an old goal: the arm may have been moved
                # by hand (or recalibrated) since torque went off, and an old goal would swing it there.
                j.cmd = j.pos
                j.target = j.clamp(j.pos)
                j.hold_until = time.monotonic() + 0.4  # drop stale dashboard targets still in flight
                # start exactly where we are; the rate limiter walks toward target
                raw = j.to_raw(j.cmd)
                self.bus.sync_write(ADDR_GOAL, {j.id: bytes([raw & 0xFF, raw >> 8, 0, 0, 0, 0])})
                log(f"TRACE torque-on {n}: present raw {j.raw} = {math.degrees(j.pos):.1f}deg, goal written raw {raw}")
                self.trace_until = time.monotonic() + 3.0
                self.bus.write(j.id, ADDR_ACC, [self.args.acceleration])
            ok = self.bus.write(j.id, ADDR_TORQUE, [1 if on else 0])
            if ok:
                j.torque = on
            if not on:
                j.target = j.cmd = j.pos
        return refused

    def estop(self):
        for j in self.joints.values():
            if j.online or self.connected:
                try:
                    self.bus.write(j.id, ADDR_TORQUE, [0])
                except Exception:
                    pass
            j.torque = False
            j.target = j.cmd = j.pos

    # ---------------------------------------------------------------- ID setup
    def bus_scan(self):
        """Ping every ID (0-253). Returns {'motors': [...], 'garbled': [ids]}. Takes ~3 s."""
        motors, garbled = [], []
        for sid in range(0, 254):
            st = self.bus.probe(sid)
            if st == "garbled":
                # confirm: a real ID clash garbles every time, line noise doesn't
                retries = [self.bus.probe(sid) for _ in range(3)]
                if "ok" in retries:
                    st = "ok"
                elif retries.count("garbled") >= 2:
                    garbled.append(sid)
                    continue
                else:
                    continue
            if st == "ok":
                motors.append(self.motor_info(sid))
        self.scan()
        return {"motors": motors, "garbled": garbled}

    def motor_info(self, sid):
        m = self.bus.read(sid, ADDR_MODEL, 2)
        p = self.bus.read(sid, ADDR_PRESENT, 8)
        t = self.bus.read(sid, ADDR_TORQUE, 1)
        joint = next((j.name for j in self.joints.values() if j.id == sid), None)
        raw = (p[0] | p[1] << 8) if p else None
        return {
            "id": sid, "online": p is not None, "model": (m[0] | m[1] << 8) if m else None, "joint": joint,
            # same angle the 3D dashboard shows: includes the joint's centre and direction
            "raw": raw, "deg": (round(math.degrees(self.joints[joint].from_raw(raw)), 1) if joint else round((raw - REST_RAW) * 360 / COUNTS, 1)) if raw is not None else None,
            "volt": p[6] / 10 if p else None, "temp": p[7] if p else None, "torque": bool(t and t[0]),
        }

    def read_ids(self, ids):
        """Fast read of specific IDs (for live watching after a scan)."""
        return {"motors": [self.motor_info(i) for i in ids]}

    def assign_id(self, new_id):
        """Give the single connected motor a new ID. Refuses unless exactly one motor answers."""
        if not 0 <= new_id <= 252:
            return False, "ID must be 0-252"
        found = self.bus_scan()
        motors, garbled = found["motors"], found["garbled"]
        if garbled:
            others = f" plus clean ID {[m['id'] for m in motors]}" if motors else ""
            return False, (f"Corrupted replies on ID {garbled}{others}: a motor with that ID has a loose/damaged "
                           "cable, or two motors share it. Unplug every motor except the one you want to set.")
        if len(motors) == 0:
            return False, "No motor found. Check the cable and the motor power supply."
        if len(motors) > 1:
            return False, f"{len(motors)} motors found (IDs {[m['id'] for m in motors]}). Connect only the one you want to set."
        old = motors[0]["id"]
        if old == new_id:
            return True, f"Motor is already ID {new_id}"
        self.bus.write(old, ADDR_TORQUE, [0])          # never re-ID a powered motor
        self.bus.write_noreply(old, ADDR_LOCK, [0])    # unlock EEPROM
        self.bus.write_noreply(old, ADDR_ID, [new_id])
        self.bus.write_noreply(new_id, ADDR_LOCK, [1]) # relock under the new ID
        time.sleep(0.05)
        d = self.bus.read_patient(new_id, ADDR_ID, 1)
        ok = d is not None and d[0] == new_id and self.bus.read_patient(old, ADDR_ID, 1, attempts=2) is None
        self.scan()
        if not ok:
            return False, f"Wrote ID {old} -> {new_id} but it didn't verify. Power-cycle the motor and scan again."
        return True, f"Motor ID {old} -> {new_id} (stored in the motor's EEPROM)"

    def zero(self, ids, settle_s=2.0, pose="rest"):
        """SO-100-style homing: make each motor's current position read 2047 (the middle of the
        encoder, so the joint's range never crosses the 0/4095 wrap) and remember which joint angle
        that is. Mirrors Orion's `oriond servo zero`: torque off, require 2 s of stillness, write
        with read-back, verify +/-8 counts, restore every old value on any failure. Homing clears
        the joint's recorded range (it was in the old counts) and resets the motor limits to 0-4095."""
        ids = sorted(set(int(i) for i in ids))
        if not ids:
            return False, "No motors selected.", []
        if self.recording is not None:
            return False, "Range recording is running: finish or cancel it first.", []
        if pose not in CAL_POSES:
            return False, f"Unknown calibration pose '{pose}'.", []
        angles = CAL_POSES[pose]["angles"]
        by_id = {j.id: j for j in self.joints.values()}
        goal = {sid: REST_RAW for sid in ids}
        # hand-held poses wobble a little more than one resting on its own stops
        tolerance = 10 if pose == "rest" else 25
        bus = self.bus

        def rd(sid, addr, n):
            d = bus.read_patient(sid, addr, n)
            if d is None:
                raise IOError(f"motor {sid} did not answer (register {addr}) after 5 tries")
            return d[0] | (d[1] << 8) if n == 2 else d[0]

        for sid in ids:
            bus.write(sid, ADDR_TORQUE, [0])
        for j in self.joints.values():
            if j.id in ids:
                j.torque = False
        old, old_lim, first, lo, hi = {}, {}, {}, {}, {}
        try:
            for sid in ids:
                if rd(sid, ADDR_MODEL, 2) != STS3215_MODEL:
                    return False, f"Motor {sid} is not an STS3215.", []
                old[sid] = rd(sid, ADDR_OFFSET, 2)
                old_lim[sid] = (rd(sid, ADDR_MIN_LIMIT, 2), rd(sid, ADDR_MAX_LIMIT, 2))
                first[sid] = rd(sid, ADDR_PRESENT, 2)
                lo[sid] = hi[sid] = 0
            t0 = time.monotonic()
            while time.monotonic() - t0 < settle_s:
                time.sleep(0.02)
                for sid in ids:
                    d = (rd(sid, ADDR_PRESENT, 2) - first[sid] + 2048) % COUNTS - 2048
                    lo[sid], hi[sid] = min(lo[sid], d), max(hi[sid], d)
                    if hi[sid] - lo[sid] > tolerance:
                        return False, f"Motor {sid} moved during the 2 s stillness check. Let go of the lamp and keep it still, then try again.", []
        except IOError as e:
            return False, f"Nothing written: {e}.", []

        def write_offset(sid, raw_value):
            self._write_verified(sid, ADDR_OFFSET, raw_value, "offset")

        readings = []
        try:
            for sid in ids:
                bus.write_noreply(sid, ADDR_LOCK, [0])
            for sid in ids:
                present = rd(sid, ADDR_PRESENT, 2)
                self._write_verified(sid, ADDR_MIN_LIMIT, 0, "min limit")
                self._write_verified(sid, ADDR_MAX_LIMIT, COUNTS - 1, "max limit")
                write_offset(sid, encode_offset(rest_offset(present, sign_mag(old[sid], 11), goal[sid])))
            for sid in ids:
                bus.write_noreply(sid, ADDR_LOCK, [1])
            time.sleep(0.05)
            for sid in ids:
                after = rd(sid, ADDR_PRESENT, 2)
                if abs(after - goal[sid]) > 8:
                    raise IOError(f"motor {sid} reads {after} after zeroing; expected {goal[sid]} ±8")
                readings.append({"id": sid, "before": first[sid], "after": after, "goal": goal[sid]})
        except IOError as e:
            problems = []
            for sid in ids:
                try:
                    bus.write_noreply(sid, ADDR_LOCK, [0])
                    write_offset(sid, old[sid])
                    self._write_verified(sid, ADDR_MIN_LIMIT, old_lim[sid][0], "min limit")
                    self._write_verified(sid, ADDR_MAX_LIMIT, old_lim[sid][1], "max limit")
                except IOError as e2:
                    problems.append(str(e2))
                bus.write_noreply(sid, ADDR_LOCK, [1])
            restored = "Old offsets restored." if not problems else f"Restore incomplete: {'; '.join(problems)}. Inspect the bus before retrying."
            self.scan()
            return False, f"Zero failed: {e}. {restored} Torque stays off.", []
        for j in self.joints.values():
            if j.id in ids:
                j.apply_cal(angles.get(j.name, 0.0), None)
                j.pos = j.cmd = j.target = None
        self.save_cal()
        self.scan()
        return True, (f"Centre set for motor{'s' if len(ids) > 1 else ''} {', '.join(map(str, ids))} in the "
                      f"{CAL_POSES[pose]['label']}. Next: record each joint's range."), readings

    def _write_verified(self, sid, addr, value, what):
        """2-byte EEPROM write (lock must be open), then read back. Never retries blindly."""
        self.bus.write_noreply(sid, addr, [value & 0xFF, value >> 8])
        time.sleep(0.02)  # let the EEPROM write finish before talking to it again
        d = self.bus.read_patient(sid, addr, 2)
        got = None if d is None else d[0] | d[1] << 8
        if got != value:
            raise IOError(f"motor {sid} {what}: wrote {value}, read {got}")

    def true_encoder(self, sid):
        """Diagnostic: read a motor's physical encoder position by setting its homing offset to 0
        for a moment, then restoring it. Torque must be off (nothing moves)."""
        j = self.by_id.get(sid)
        if j and j.torque:
            return {"error": "torque is on for this motor; release it first"}
        d = self.bus.read_patient(sid, ADDR_OFFSET, 2)
        old = d[0] | d[1] << 8
        p = self.bus.read_patient(sid, ADDR_PRESENT, 2)
        before = p[0] | p[1] << 8
        self.bus.write_noreply(sid, ADDR_LOCK, [0])
        time.sleep(0.02)
        try:
            self._write_verified(sid, ADDR_OFFSET, 0, "offset 0")
            time.sleep(0.05)
            p = self.bus.read_patient(sid, ADDR_PRESENT, 2)
            enc = p[0] | p[1] << 8
        finally:
            self._write_verified(sid, ADDR_OFFSET, old, "restore offset")
            self.bus.write_noreply(sid, ADDR_LOCK, [1])
            time.sleep(0.02)
        p = self.bus.read_patient(sid, ADDR_PRESENT, 2)
        after = p[0] | p[1] << 8
        return {"offset_reg": old, "offset": sign_mag(old, 11), "present_before": before, "encoder": enc, "present_after": after}

    def set_phase(self, sid, value):
        """Write the 1-byte phase register (EEPROM 18). Torque must be off. Returns old and new."""
        j = self.by_id.get(sid)
        if j is None or j.torque:
            return {"error": "motor unknown or torque on"}
        if not 0 <= value <= 255:
            return {"error": "value 0-255"}
        old = self.bus.read_patient(sid, 18, 1)[0]
        self.bus.write(sid, ADDR_TORQUE, [0])
        self.bus.write_noreply(sid, ADDR_LOCK, [0])
        time.sleep(0.02)
        self.bus.write_noreply(sid, 18, [value])
        time.sleep(0.03)
        self.bus.write_noreply(sid, ADDR_LOCK, [1])
        time.sleep(0.02)
        got = self.bus.read_patient(sid, 18, 1)[0]
        log(f"phase ID {sid}: {old} -> {got} (asked {value})")
        return {"old": old, "now": got}

    def step_test(self, sid, step=40, limit=150, abort=300):
        """Diagnostic: at low strength, hold for 0.4 s then ask for a small step; returns samples.
        Tells whether the motor moves toward its goal (normal) or away (inverted drive)."""
        j = self.by_id.get(sid)
        if j is None or j.torque:
            return {"error": "motor unknown or torque already on"}
        rd = lambda: (lambda p: p[0] | p[1] << 8)(self.bus.read_patient(sid, ADDR_PRESENT, 2))
        def goal(v):
            self.bus.write(sid, ADDR_GOAL, [v & 0xFF, v >> 8, 0, 0, 0, 0])
        out = {"samples": []}
        try:
            self.bus.write(sid, 48, [limit & 0xFF, limit >> 8])      # torque limit (RAM)
            start = rd()
            goal(start)
            self.bus.write(sid, ADDR_TORQUE, [1])
            t0 = time.monotonic()
            stepped = False
            while time.monotonic() - t0 < 1.4:
                if not stepped and time.monotonic() - t0 > 0.4:
                    goal(start + step)
                    stepped = True
                p = rd()
                ld = self.bus.read_patient(sid, 60, 2)
                load = sign_mag(ld[0] | ld[1] << 8, 10) if ld else None
                out["samples"].append([round(time.monotonic() - t0, 2), p, load])
                if abs(p - start) > abort:  # runaway: stop at once
                    out["aborted"] = True
                    break
                time.sleep(0.04)
            out.update(start=start, goal_after=start + step)
        finally:
            self.bus.write(sid, ADDR_TORQUE, [0])
            self.bus.write(sid, 48, [1000 & 0xFF, 1000 >> 8])
        return out

    # ------------------------------------------------------- range calibration
    def range_start(self, names):
        if any(j.torque for j in self.joints.values()):
            return False, "A motor has torque on. Release it first."
        names = [n for n in names if n in self.joints and self.joints[n].online]
        if not names:
            return False, "None of the selected joints are online."
        self.recording = {n: [self.joints[n].raw, self.joints[n].raw] for n in names}
        return True, "Recording. Move each joint slowly, by hand, to both of its end stops."

    def range_status(self):
        out = {}
        for n, j in self.joints.items():
            rec = (self.recording or {}).get(n)
            out[n] = {"id": j.id, "online": j.online, "raw": j.raw, "home": j.home,
                      "min": j.min, "max": j.max, "urdfMin": j.urdf_min, "urdfMax": j.urdf_max,
                      "saved": list(j.range_raw) if j.range_raw else None, "reversed": j.dir != j.profile_dir,
                      "seen": rec if rec else None,
                      "seenDeg": [math.degrees(j.from_raw(v)) for v in rec] if rec and None not in rec else None}
        return {"recording": self.recording is not None, "joints": out}

    def set_reversed(self, name, reverse, keep_angle=False):
        """Flip which way a motor turns relative to the model. By default the centre stays put
        (raw 2047 = home angle) and the mapping mirrors around it: right after a proper centring.
        keep_angle=True instead keeps the current reading and shifts the centre (old behaviour)."""
        j = self.joints.get(name)
        if not j:
            return False, f"Unknown joint {name}."
        if self.recording is not None:
            return False, "Range recording is running: finish or cancel it first."
        if j.torque and j.raw is None:
            return False, f"{name} has torque on and no position reading yet. Try again in a moment."
        # Safe with torque on: the command is re-expressed in the new direction from the measured raw
        # position, so the goal register stays where the motor already is and nothing moves. Dashboard
        # targets for this joint are ignored briefly while connected dashboards resync to the new angle.
        before = j.from_raw(j.raw) if j.raw is not None else None
        j.dir = -j.profile_dir if reverse else j.profile_dir
        if before is not None and keep_angle:
            # keep the joint at the same angle right now, so only the direction of motion flips
            j.home = before - (j.raw - REST_RAW) * j.dir * TWO_PI / COUNTS
        j.apply_cal(None, j.range_raw)
        if j.raw is not None:
            j.pos = j.from_raw(j.raw)
        j.cmd = j.target = j.pos
        j.hold_until = time.monotonic() + 1.5
        self.save_cal()
        return True, f"{name} (ID {j.id}) is now {'reversed' if reverse else 'normal'}. Range {math.degrees(j.min):.0f}° … {math.degrees(j.max):.0f}°."

    def adjust_offset(self, name, delta_deg):
        """Shift which joint angle the motor's centre means (software only, nothing written to the
        motor). Safe with torque on for the same reason as set_reversed: the motor keeps holding."""
        j = self.joints.get(name)
        if not j:
            return False, f"Unknown joint {name}."
        if self.recording is not None:
            return False, "Range recording is running: finish or cancel it first."
        if not math.isfinite(delta_deg) or abs(delta_deg) > 360:
            return False, "Offset step must be between -360 and 360 degrees."
        j.home += math.radians(delta_deg)
        j.apply_cal(None, j.range_raw)
        if j.raw is not None:
            j.pos = j.from_raw(j.raw)
        j.cmd = j.target = j.pos
        j.hold_until = time.monotonic() + 1.5
        self.save_cal()
        now = f" Now reads {math.degrees(j.pos):.1f}°." if j.pos is not None else ""
        return True, f"{name} (ID {j.id}) offset {delta_deg:+g}° (centre = {math.degrees(j.home):.1f}°).{now}"

    def range_cancel(self):
        self.recording = None
        return True, "Range recording cancelled; nothing saved."

    def range_save(self):
        if self.recording is None:
            return False, "Not recording.", {}
        rec, self.recording = self.recording, None
        good = {n: (lo, hi) for n, (lo, hi) in rec.items() if lo is not None and hi - lo >= MIN_RANGE_COUNTS}
        skipped = [n for n in rec if n not in good]
        if not good:
            return False, "No joint moved more than ~9°. Nothing saved.", {}
        bus, done, problems = self.bus, [], []
        for n, (lo, hi) in good.items():
            j = self.joints[n]
            try:
                bus.write_noreply(j.id, ADDR_LOCK, [0])
                self._write_verified(j.id, ADDR_MIN_LIMIT, lo, "min limit")
                self._write_verified(j.id, ADDR_MAX_LIMIT, hi, "max limit")
                j.apply_cal(None, (lo, hi))
                done.append(n)
            except IOError as e:
                problems.append(str(e))
            finally:
                bus.write_noreply(j.id, ADDR_LOCK, [1])
        self.save_cal()
        for n in done:
            j = self.joints[n]
            j.target = j.cmd = j.pos
        parts = [f"Saved ranges for {', '.join(done)}." if done else "No ranges saved."]
        if skipped:
            parts.append(f"Not moved enough, kept as before: {', '.join(skipped)}.")
        if problems:
            parts.append("Problems: " + "; ".join(problems))
        return bool(done) and not problems, " ".join(parts), {n: self.joints[n].describe() for n in done}

    def set_targets(self, targets):
        for n, v in targets.items():
            j = self.joints.get(n)
            if j is None or v is None or not isinstance(v, (int, float)) or not math.isfinite(v):
                continue
            if time.monotonic() < j.hold_until:
                continue
            if time.monotonic() < getattr(self, "trace_until", 0) and abs(float(v) - (j.target or 0)) > 0.02:
                log(f"TRACE dashboard target {n}: {math.degrees(float(v)):.1f}deg (was {math.degrees(j.target or 0):.1f}, pos {math.degrees(j.pos or 0):.1f})")
            j.target = j.clamp(float(v))

    def hold(self):
        for j in self.joints.values():
            if j.pos is not None:
                j.target = j.cmd if j.cmd is not None else j.pos

    def state(self):
        return {
            "type": "state", "t": time.time(), "connected": self.connected, "status": self.status,
            "hz": round(self.loop_hz, 1), "maxVel": self.max_vel,
            "joints": {n: j.snapshot() for n, j in self.joints.items()},
        }

    def hello(self):
        return {
            "type": "hello", "version": 1, "sim": bool(self.args.sim), "port": getattr(self.bus, "port", None),
            "ips": local_ips(),
            "joints": {n: j.describe() for n, j in self.joints.items()}, "maxVel": self.max_vel,
        }


FAULTY_FILE = Path(__file__).resolve().parent / "faulty_motors.json"


def faulty_motors():
    """Joints that must never be powered (hardware fault found). Edit or delete the file to change."""
    try:
        return set(json.loads(FAULTY_FILE.read_text()))
    except (OSError, ValueError):
        return set()


def local_ips():
    """This Pi's LAN IPv4 address(es), so dashboards can fall back to them if .local lookup fails."""
    import socket
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect(("192.0.2.1", 9))  # no packet is sent; this just picks the outgoing interface
            return [s.getsockname()[0]]
    except OSError:
        return []


def load_profile(path):
    try:
        data = json.loads(Path(path).expanduser().read_text())
        log("joint profile:", path)
        return data["joints"]
    except Exception as e:
        log(f"using built-in V2 joint profile ({e})")
        return DEFAULT_PROFILE


# -------------------------------------------------------------- websocket/http
WS_MAGIC = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"


class Client:
    def __init__(self, reader, writer):
        self.r, self.w = reader, writer
        self.addr = writer.get_extra_info("peername")
        self.closed = False

    async def send(self, obj):
        if self.closed:
            return
        data = json.dumps(obj, separators=(",", ":")).encode()
        n = len(data)
        if n < 126:
            hdr = struct.pack("!BB", 0x81, n)
        elif n < 65536:
            hdr = struct.pack("!BBH", 0x81, 126, n)
        else:
            hdr = struct.pack("!BBQ", 0x81, 127, n)
        try:
            self.w.write(hdr + data)
            await asyncio.wait_for(self.w.drain(), 1.0)
        except Exception:
            self.closed = True

    async def recv(self):
        while True:
            b0, b1 = await self.r.readexactly(2)
            op, n = b0 & 0x0F, b1 & 0x7F
            if n == 126:
                n = struct.unpack("!H", await self.r.readexactly(2))[0]
            elif n == 127:
                n = struct.unpack("!Q", await self.r.readexactly(8))[0]
            if n > 1 << 20:
                raise ValueError("frame too large")
            mask = await self.r.readexactly(4) if b1 & 0x80 else b"\0\0\0\0"
            payload = bytearray(await self.r.readexactly(n))
            for i in range(n):
                payload[i] ^= mask[i & 3]
            if op == 0x8:
                raise ConnectionError("closed")
            if op == 0x9:  # ping -> pong
                self.w.write(bytes([0x8A, len(payload)]) + payload)
                continue
            if op in (0x1, 0x2):
                return payload.decode("utf-8", "replace")


class Server:
    def __init__(self, robot, args):
        self.robot = robot
        self.args = args
        self.clients = set()
        self.controller = None  # the client allowed to move the arm
        self.www = Path(args.www).resolve() if args.www else None
        self.pool = None
        self.leds = LedStrip(Path(__file__).resolve().parent / "leds.json", sim=args.sim, log=log)

    async def bus(self, fn, *a):
        return await asyncio.get_running_loop().run_in_executor(self.pool, fn, *a)

    async def control_loop(self):
        period = 1.0 / self.args.rate
        last = time.monotonic()
        hz_t, hz_n = last, 0
        while True:
            now = time.monotonic()
            dt = min(0.1, now - last)
            last = now
            if not self.robot.connected:
                await self.bus(self.robot.connect)
                if not self.robot.connected:
                    await self.broadcast(self.robot.state())
                    await asyncio.sleep(2.0)
                    last = time.monotonic()
                    continue
                await self.broadcast(self.robot.hello())
            await self.bus(self.robot.tick, dt)
            hz_n += 1
            if now - hz_t >= 1.0:
                self.robot.loop_hz = hz_n / (now - hz_t)
                hz_t, hz_n = now, 0
            await self.broadcast(self.robot.state())
            await asyncio.sleep(max(0.0, period - (time.monotonic() - now)))

    async def broadcast(self, msg):
        for c in list(self.clients):
            await c.send(msg)
            if c.closed:
                self.clients.discard(c)

    async def handle(self, reader, writer):
        try:
            req = await asyncio.wait_for(reader.readuntil(b"\r\n\r\n"), 10)
        except Exception:
            writer.close()
            return
        lines = req.decode("latin1").split("\r\n")
        try:
            method, path, _ = lines[0].split(" ", 2)
        except ValueError:
            writer.close()
            return
        headers = {}
        for ln in lines[1:]:
            if ":" in ln:
                k, v = ln.split(":", 1)
                headers[k.strip().lower()] = v.strip()
        if headers.get("upgrade", "").lower() == "websocket":
            await self.websocket(reader, writer, headers)
        elif path.startswith("/api/"):
            await self.api(writer, method, path)
        else:
            await self.static(writer, method, path)

    async def api(self, writer, method, path):
        """Plain HTTP/JSON for the simple motor setup page (no WebSocket needed).
        GET  /api/scan            -> every motor on the bus (IDs 0-253, ~3 s)
        GET  /api/read?ids=1,2    -> fast read of specific IDs
        POST /api/set_id?id=N     -> give the ONE connected motor ID N
        GET  /api/status          -> bridge/bus status"""
        from urllib.parse import urlsplit, parse_qs
        u = urlsplit(path)
        q = {k: v[0] for k, v in parse_qs(u.query).items()}
        r = self.robot
        status = "200 OK"
        try:
            if u.path == "/api/status":
                body = {"connected": r.connected, "status": r.status, "port": getattr(r.bus, "port", None), "sim": bool(self.args.sim)}
            elif not r.connected:
                body = {"error": f"Servo bus not connected: {r.status}"}
            elif any(j.torque for j in r.joints.values()) and u.path in ("/api/scan", "/api/set_id", "/api/zero", "/api/range/start"):
                body = {"error": "A motor has torque on. Press E-STOP or Release in the main dashboard first."}
            elif u.path == "/api/scan":
                body = await self.bus(r.bus_scan)
            elif u.path == "/api/read":
                ids = [int(x) for x in q.get("ids", "").split(",") if x.strip().isdigit()][:20]
                body = await self.bus(r.read_ids, ids)
            elif u.path == "/api/encoder":
                body = await self.bus(r.true_encoder, int(q.get("id", "0") or 0))
                log("encoder probe:", body)
            elif u.path == "/api/phase":
                body = await self.bus(r.set_phase, int(q.get("id", "0") or 0), int(q.get("value", "-1")))
            elif u.path == "/api/steptest":
                body = await self.bus(r.step_test, int(q.get("id", "0") or 0), int(q.get("step", "40")),
                                      int(q.get("limit", "150")), int(q.get("abort", "300")))
                log("step test:", body)
            elif u.path == "/api/regs":  # read-only register dump of one motor, for diagnosis
                sid = int(q.get("id", "0") or 0)
                def dump():
                    out = {}
                    for name, addr, n in (("min_limit", 9, 2), ("max_limit", 11, 2), ("max_torque", 16, 2),
                                          ("offset", 31, 2), ("phase", 18, 1), ("cw_dead", 26, 1), ("ccw_dead", 27, 1), ("p_gain", 21, 1), ("d_gain", 22, 1), ("i_gain", 23, 1), ("mode", 33, 1), ("protect_torque", 34, 1), ("protect_time", 35, 1), ("overload_torque", 36, 1), ("unload_cond", 19, 1), ("torque_on", 40, 1), ("acc", 41, 1), ("volt", 62, 1), ("current", 69, 2),
                                          ("goal", 42, 2), ("torque_limit", 48, 2), ("lock", 55, 1),
                                          ("present", 56, 2), ("load", 60, 2), ("status", 65, 1), ("moving", 66, 1)):
                        d = r.bus.read_patient(sid, addr, n) if hasattr(r.bus, "read_patient") else r.bus.read(sid, addr, n)
                        out[name] = None if d is None else (d[0] if n == 1 else d[0] | (d[1] << 8))
                    return out
                body = await self.bus(dump)
            elif u.path == "/api/set_id":
                if method != "POST":
                    body, status = {"error": "use POST"}, "405 Method Not Allowed"
                else:
                    ok, text = await self.bus(r.assign_id, int(q.get("id", -1)))
                    log("set_id (setup page):", text)
                    body = {"ok": ok, "msg": text}
                    await self.broadcast(r.hello())
            elif u.path == "/api/zero":
                if method != "POST":
                    body, status = {"error": "use POST"}, "405 Method Not Allowed"
                else:
                    ids = [int(x) for x in q.get("ids", "").split(",") if x.strip().isdigit()]
                    ok, text, readings = await self.bus(r.zero, ids, 2.0, q.get("pose", "rest"))
                    log("zero (setup page):", text)
                    body = {"ok": ok, "msg": text, "readings": readings}
                    await self.broadcast(r.hello())
            elif u.path == "/api/leds":
                if method == "POST":
                    allowed = ("on", "color", "color2", "brightness", "effect", "speed", "count", "order")
                    try:
                        self.leds.update(**{k: v for k, v in q.items() if k in allowed})
                    except ValueError as e:
                        body, status = {"error": str(e)}, "400 Bad Request"
                if status.startswith("200"):
                    body = self.leds.snapshot()
            elif u.path == "/api/offset":
                if method != "POST":
                    body, status = {"error": "use POST"}, "405 Method Not Allowed"
                else:
                    try:
                        delta = float(q.get("delta", "nan"))
                    except ValueError:
                        delta = float("nan")
                    ok, text = await self.bus(r.adjust_offset, q.get("joint", ""), delta)
                    log("offset (setup page):", text)
                    body = {"ok": ok, "msg": text}
                    await self.broadcast(r.hello())
            elif u.path == "/api/direction":
                if method != "POST":
                    body, status = {"error": "use POST"}, "405 Method Not Allowed"
                else:
                    ok, text = await self.bus(r.set_reversed, q.get("joint", ""), q.get("reverse", "0") in ("1", "true", "on"),
                                                   q.get("keep", "") == "angle")
                    log("direction (setup page):", text)
                    body = {"ok": ok, "msg": text}
                    await self.broadcast(r.hello())
            elif u.path == "/api/calibration":
                body = await self.bus(r.range_status)
                body["poses"] = {k: {"label": v["label"], "angles": v["angles"]} for k, v in CAL_POSES.items()}
            elif u.path in ("/api/range/start", "/api/range/save", "/api/range/cancel"):
                if method != "POST":
                    body, status = {"error": "use POST"}, "405 Method Not Allowed"
                elif u.path.endswith("start"):
                    ok, text = await self.bus(r.range_start, [n for n in q.get("joints", "").split(",") if n])
                    body = {"ok": ok, "msg": text}
                elif u.path.endswith("cancel"):
                    ok, text = await self.bus(r.range_cancel)
                    body = {"ok": ok, "msg": text}
                else:
                    ok, text, saved = await self.bus(r.range_save)
                    body = {"ok": ok, "msg": text, "saved": saved}
                    await self.broadcast(r.hello())
                log("range (setup page):", body.get("msg"))
            else:
                body, status = {"error": "unknown endpoint"}, "404 Not Found"
        except Exception as e:
            log("api error:", e)
            body, status = {"error": f"{type(e).__name__}: {e}"}, "500 Internal Server Error"
        data = json.dumps(body).encode()
        hdr = (f"HTTP/1.1 {status}\r\nContent-Type: application/json\r\nContent-Length: {len(data)}\r\n"
               "Cache-Control: no-store\r\nAccess-Control-Allow-Origin: *\r\nConnection: close\r\n\r\n")
        writer.write(hdr.encode() + data)
        try:
            await writer.drain()
        finally:
            writer.close()

    async def static(self, writer, method, path):
        path = path.split("?", 1)[0]
        if path == "/":
            path = "/index.html"
        body, status, ctype = b"not found", "404 Not Found", "text/plain"
        if self.www:
            f = (self.www / path.lstrip("/")).resolve()
            if str(f).startswith(str(self.www)) and f.is_file():
                body, status = f.read_bytes(), "200 OK"
                ctype = mimetypes.guess_type(str(f))[0] or "application/octet-stream"
        cache = "public, max-age=86400" if "/meshes/" in path else "no-cache"
        hdr = f"HTTP/1.1 {status}\r\nContent-Type: {ctype}\r\nContent-Length: {len(body)}\r\nCache-Control: {cache}\r\nConnection: close\r\n\r\n"
        writer.write(hdr.encode() + (body if method != "HEAD" else b""))
        try:
            await writer.drain()
        finally:
            writer.close()

    async def websocket(self, reader, writer, headers):
        key = headers.get("sec-websocket-key", "")
        accept = base64.b64encode(hashlib.sha1((key + WS_MAGIC).encode()).digest()).decode()
        writer.write(("HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
                      f"Sec-WebSocket-Accept: {accept}\r\n\r\n").encode())
        await writer.drain()
        c = Client(reader, writer)
        self.clients.add(c)
        log("dashboard connected", c.addr)
        await c.send(self.robot.hello())
        try:
            while True:
                msg = json.loads(await c.recv())
                await self.on_message(c, msg)
        except (asyncio.IncompleteReadError, ConnectionError, ValueError, OSError):
            pass
        finally:
            c.closed = True
            self.clients.discard(c)
            if self.controller is c:
                self.controller = None
                self.robot.hold()
                log("controller left; holding position")
                await self.tell_control()
            log("dashboard disconnected", c.addr)
            writer.close()

    async def tell_control(self):
        """Tell every dashboard whether it is the one allowed to move the arm."""
        for k in list(self.clients):
            try:
                await k.send({"type": "control", "you": k is self.controller, "taken": self.controller is not None})
            except (ConnectionError, OSError):
                pass

    async def on_message(self, c, msg):
        t = msg.get("type")
        r = self.robot
        if t == "estop":  # anyone can stop the robot
            await self.bus(r.estop)
            log("E-STOP from", c.addr)
            await self.broadcast({"type": "event", "level": "warn", "msg": "E-STOP: torque off on all servos"})
            return
        if t == "ping":
            await c.send({"type": "pong", "t": msg.get("t")})
            return
        if t == "leds_frame":  # live LED frames from character mode (lights only, no motors)
            try:
                self.leds.set_live(msg.get("px", ""), msg.get("hold", 0.6))
            except (ValueError, TypeError):
                pass
            return
        if t == "leds_info":
            await c.send({"type": "leds", **{k: v for k, v in self.leds.snapshot().items() if k != "pixels"}})
            return
        if t == "claim":
            if self.controller is not c:
                self.controller = c
                self.robot.hold()  # start from where the arm is, not from the previous dashboard's goal
                log("control claimed by", c.addr)
            await self.tell_control()
            return
        if self.controller is None:
            self.controller = c
            await self.tell_control()
        if self.controller is not c:
            await c.send({"type": "event", "level": "warn", "msg": "another dashboard has control; claim it first"})
            return
        if t == "target":
            r.set_targets(msg.get("joints", {}))
        elif t == "torque":
            names = msg.get("joints") or [n for n, j in r.joints.items() if j.online]
            refused = await self.bus(r.set_torque, names, bool(msg.get("on")))
            for w in refused:
                log("refused:", w)
                await self.broadcast({"type": "event", "level": "warn", "msg": w})
            done = [n for n in names if r.joints.get(n) and r.joints[n].torque == bool(msg.get("on"))]
            if done:
                await self.broadcast({"type": "event", "level": "info", "msg": f"torque {'ON' if msg.get('on') else 'OFF'}: {', '.join(done)}"})
        elif t == "config":
            if "maxVel" in msg:
                r.max_vel = max(0.05, min(self.args.velocity_cap, float(msg["maxVel"])))
        elif t == "rescan":
            await self.bus(r.scan)
            await self.broadcast(r.hello())
        elif t == "bus_scan":
            if any(j.torque for j in r.joints.values()):
                await c.send({"type": "bus_scan", "error": "Release torque before scanning the bus."})
                return
            res = await self.bus(r.bus_scan)
            await c.send({"type": "bus_scan", **res})
            await self.broadcast(r.hello())
        elif t == "set_id":
            if any(j.torque for j in r.joints.values()):
                await c.send({"type": "set_id", "ok": False, "msg": "Release torque on all motors first."})
                return
            ok, text = await self.bus(r.assign_id, int(msg.get("id", -1)))
            log("set_id:", text)
            await c.send({"type": "set_id", "ok": ok, "msg": text, "id": msg.get("id")})
            await self.broadcast(r.hello())

    async def run(self):
        from concurrent.futures import ThreadPoolExecutor
        self.pool = ThreadPoolExecutor(max_workers=1)
        import threading
        self.leds.open()
        self.led_stop = threading.Event()
        threading.Thread(target=self.leds.run_forever, args=(self.led_stop,), daemon=True, name="leds").start()
        # 0.0.0.0 means every interface: let asyncio bind IPv4 and IPv6 (orion.local may resolve to either)
        host = None if self.args.host in ("0.0.0.0", "", "::") else self.args.host
        srv = await asyncio.start_server(self.handle, host, self.args.http_port)
        log(f"Orion bridge on http://{self.args.host}:{self.args.http_port}/  (ws same port)  sim={bool(self.args.sim)}")
        servers = [srv.serve_forever()]
        # HTTPS + WSS on a second port: phones only allow game controllers (and cameras) on secure pages
        if self.args.https_port:
            try:
                ctx = https_context(Path(__file__).resolve().parent)
                srv_tls = await asyncio.start_server(self.handle, host, self.args.https_port, ssl=ctx)
                servers.append(srv_tls.serve_forever())
                log(f"secure dashboard on https://orion.local:{self.args.https_port}/  (accept the certificate warning once)")
            except Exception as e:  # noqa: BLE001
                log(f"https disabled: {e}")
        async with srv:
            await asyncio.gather(*servers, self.control_loop())


def https_context(folder):
    """Self-signed certificate for orion.local, made once with openssl and kept next to the bridge."""
    import ssl
    import subprocess
    cert, key = folder / "cert.pem", folder / "key.pem"
    if not (cert.exists() and key.exists()):
        ips = subprocess.run(["hostname", "-I"], capture_output=True, text=True).stdout.split()
        san = ",".join(["DNS:orion.local", "DNS:orion", "DNS:localhost"] + [f"IP:{ip}" for ip in ips if ":" not in ip])
        subprocess.run(["openssl", "req", "-x509", "-newkey", "rsa:2048", "-nodes", "-keyout", str(key), "-out", str(cert),
                        "-days", "3650", "-subj", "/CN=orion.local", "-addext", f"subjectAltName={san}"],
                       check=True, capture_output=True)
        log(f"made a self-signed certificate ({san})")
    ctx = ssl.create_default_context(ssl.Purpose.CLIENT_AUTH)
    ctx.load_cert_chain(cert, key)
    return ctx


def main():
    here = Path(__file__).resolve().parent
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--port", default="auto", help="serial port (default: auto-detect USB adapter)")
    p.add_argument("--baud", type=int, default=1_000_000)
    p.add_argument("--profile", default="~/orion/hardware/profiles/v2-joints.json")
    p.add_argument("--host", default="0.0.0.0")
    p.add_argument("--http-port", type=int, default=8765)
    p.add_argument("--https-port", type=int, default=8443, help="secure dashboard port for phones (0 = off)")
    p.add_argument("--www", default=str(here / "www") if (here / "www").is_dir() else str(here.parent / "web"))
    p.add_argument("--rate", type=float, default=50.0, help="control loop Hz")
    p.add_argument("--max-velocity", type=float, default=1.5, help="starting joint speed limit, rad/s")
    p.add_argument("--velocity-cap", type=float, default=7.0, help="hard ceiling the dashboard can't exceed, rad/s")
    p.add_argument("--acceleration", type=int, default=40, help="STS3215 acceleration register (0-254)")
    p.add_argument("--sim", action="store_true", help="fake servos (no hardware needed)")
    p.add_argument("--sim-ids", type=lambda s: [int(x) for x in s.split(",")], default=None)
    args = p.parse_args()
    if not args.sim and serial is None:
        sys.exit("pyserial missing: sudo apt install python3-serial (or use --sim)")
    robot = Robot(args)
    try:
        asyncio.run(Server(robot, args).run())
    except KeyboardInterrupt:
        pass
    finally:
        try:
            robot.hold()
        except Exception:
            pass
        log("bridge stopped (servos keep their last state)")


if __name__ == "__main__":
    main()
