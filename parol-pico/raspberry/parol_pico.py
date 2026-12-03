"""Raspberry Pi interface to the PAROL6 Pico motion controller.

    from parol_pico import Robot
    with Robot.connect() as r:          # finds the Pico by USB name
        r.setup_drivers()               # TMC5160 currents / microstepping over SPI
        r.enable()
        r.home()                        # one joint at a time, in config order
        r.move_joints([0, -90, 180, 0, 0, 180])      # degrees, synchronized motion
        r.move_joints([20, -60, 150, 0, 30, 180], speed=0.5)
        print(r.joints())

The Pi plans the motion (synchronized trapezoidal profile) and streams it to the Pico as
10 ms segments "be at these step positions in 10 ms". The Pico turns them into step pulses.
"""
from __future__ import annotations

import json
import math
import queue
import threading
import time
from dataclasses import asdict, dataclass, field
from pathlib import Path

import serial
import serial.tools.list_ports

TICK_US = 20
MAX_STEP_RATE = 1_000_000 // TICK_US      # 50 000 steps/s per joint (firmware limit)
SEG_US = 10_000                           # 10 ms segments
QLEN = 128


class RobotError(Exception):
    pass


class RobotFault(RobotError):
    """E-stop, limit switch hit, overspeed, homing failure."""


# ---------------------------------------------------------------- configuration
@dataclass
class JointConfig:
    name: str
    ratio: float                 # gearbox / belt reduction
    min_deg: float
    max_deg: float
    home_at: str = "min"         # which end of the range the home sensor is at: "min" / "max"
    home_deg: float | None = None  # joint angle when homed. CALIBRATE with `calibrate` in the CLI
    invert: bool = False         # flip if the joint turns the wrong way
    microsteps: int = 32
    max_vel: float = 45.0        # deg/s
    max_acc: float = 90.0        # deg/s^2
    home_vel: float = 10.0       # deg/s while searching for the sensor
    backoff_deg: float = 2.0
    run_ma: int = 1000           # motor RMS current while moving
    hold_ma: int = 500           # current at standstill (less heat in the plastic!)

    @property
    def steps_per_deg(self) -> float:
        return 200 * self.microsteps * self.ratio / 360.0

    @property
    def home_angle(self) -> float:
        if self.home_deg is not None:
            return self.home_deg
        return self.min_deg if self.home_at == "min" else self.max_deg

    @property
    def home_dir(self) -> int:
        """Direction in STEPS towards the sensor."""
        d = -1 if self.home_at == "min" else 1
        return -d if self.invert else d

    def deg_to_steps(self, deg: float) -> int:
        s = (deg - self.home_angle) * self.steps_per_deg
        return round(-s if self.invert else s)

    def steps_to_deg(self, steps: int) -> float:
        s = -steps if self.invert else steps
        return self.home_angle + s / self.steps_per_deg


@dataclass
class RobotConfig:
    joints: list[JointConfig]
    home_order: list[int] = field(default_factory=lambda: [4, 5, 3, 0, 2, 1])
    standby: list[float] = field(default_factory=lambda: [0, -90, 180, 0, 0, 180])
    rsense_ohm: float = 0.075    # sense resistor on your TMC5160 modules (check! some use 0.05)

    @staticmethod
    def parol6() -> "RobotConfig":
        # Ratios / limits from the PAROL6 docs. Motor currents assume the BOM motors:
        # 17HS24-2104S (2.1 A) on J2/J3, 17HS16-2004S1 (2 A) on J1/J4/J5, 17HS08-1004S (1 A) on J6.
        # Check which motor sits on which joint in YOUR build before raising currents.
        J = JointConfig
        return RobotConfig(joints=[
            J("J1", 6.4, -123.046875, 123.046875, "min", run_ma=1400, hold_ma=700),
            J("J2", 20.0, -145.0088, -3.375, "min", run_ma=1500, hold_ma=900),
            J("J3", 18.0952381, 107.866, 287.8675, "max", run_ma=1500, hold_ma=900),
            J("J4", 4.0, -105.46975, 105.46975, "min", run_ma=1200, hold_ma=600),
            J("J5", 4.0, -90.0, 90.0, "min", run_ma=1200, hold_ma=600),
            J("J6", 10.0, 0.0, 360.0, "min", run_ma=700, hold_ma=350, max_vel=90),
        ])

    def save(self, path):
        Path(path).write_text(json.dumps(asdict(self), indent=2))

    @staticmethod
    def load(path) -> "RobotConfig":
        d = json.loads(Path(path).read_text())
        d["joints"] = [JointConfig(**j) for j in d["joints"]]
        return RobotConfig(**d)

    def validate(self):
        for j in self.joints:
            cap = 0.9 * MAX_STEP_RATE / j.steps_per_deg
            if j.max_vel > cap:
                raise ValueError(f"{j.name}: max_vel {j.max_vel} deg/s > {cap:.0f} deg/s step-rate limit")


# ---------------------------------------------------------------- trajectory
def plan_trapezoid(start: list[float], end: list[float], cfg: RobotConfig, speed: float = 1.0,
                   dt: float = SEG_US / 1e6) -> list[list[float]]:
    """Synchronized move: all joints start and stop together on one trapezoidal profile.
    Returns joint angles (deg) at the END of each dt segment; last point == end exactly."""
    if not 0 < speed <= 1:
        raise ValueError("speed must be in (0, 1]")
    delta = [e - s for s, e in zip(start, end)]
    V = A = math.inf
    for d, j in zip(delta, cfg.joints):
        if abs(d) > 1e-9:
            V = min(V, j.max_vel * speed / abs(d))       # path-parameter limits (s goes 0 -> 1)
            A = min(A, j.max_acc * speed * speed / abs(d))
    if V == math.inf:
        return []
    if V * V / A > 1:          # can't reach full speed: triangular profile
        V = math.sqrt(A)
    t_acc = V / A
    T = 1 / V + t_acc
    n = max(1, math.ceil(T / dt))

    def s_at(t):
        if t >= T:
            return 1.0
        if t < t_acc:
            return 0.5 * A * t * t
        if t > T - t_acc:
            r = T - t
            return 1 - 0.5 * A * r * r
        return 0.5 * A * t_acc * t_acc + V * (t - t_acc)

    out = []
    for k in range(1, n + 1):
        s = 1.0 if k == n else s_at(k * dt)
        out.append([a + d * s for a, d in zip(start, delta)])
    return out


# ---------------------------------------------------------------- serial link
class Link:
    """Line-based link: one command -> one OK/ERR reply. EV lines are async events."""

    def __init__(self, port: str, on_event=None):
        self.ser = serial.Serial(port, 115200, timeout=0.05)  # baud is ignored by USB CDC
        self.replies: queue.Queue[str] = queue.Queue()
        self.on_event = on_event
        self.lock = threading.Lock()
        self.alive = True
        self.reader = threading.Thread(target=self._read_loop, daemon=True)
        self.reader.start()

    def _read_loop(self):
        buf = b""
        while self.alive:
            try:
                # read what's there NOW (at least 1 byte, waits max 50 ms). A plain read(256)
                # would sit on every reply until the timeout -> 50 ms per command.
                chunk = self.ser.read(self.ser.in_waiting or 1)
            except serial.SerialException:
                if self.on_event:
                    self.on_event(["DISCONNECTED"])
                return
            if not chunk:
                continue
            buf += chunk
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                line = raw.decode(errors="replace").strip()
                if not line:
                    continue
                if line.startswith("EV "):
                    if self.on_event:
                        self.on_event(line.split()[1:])
                else:
                    self.replies.put(line)

    def cmd(self, text: str, timeout: float = 1.0) -> list[str]:
        with self.lock:
            while not self.replies.empty():  # drop stale replies
                self.replies.get_nowait()
            self.ser.write((text + "\n").encode())
            try:
                line = self.replies.get(timeout=timeout)
            except queue.Empty:
                raise RobotError(f"no reply to {text.split()[0]!r} (Pico disconnected?)") from None
        parts = line.split()
        if parts[0] == "ERR":
            raise RobotError(f"{text.split()[0]} rejected: {line}")
        return parts[1:]

    def close(self):
        self.alive = False
        self.reader.join(timeout=1)
        self.ser.close()


# ---------------------------------------------------------------- TMC5160 settings
class TMC:
    GCONF, IOIN, GLOBALSCALER, IHOLD_IRUN, TPOWERDOWN, CHOPCONF, DRV_STATUS = 0x00, 0x04, 0x0B, 0x10, 0x11, 0x6C, 0x6F
    MRES = {256: 0, 128: 1, 64: 2, 32: 3, 16: 4, 8: 5, 4: 6, 2: 7, 1: 8}

    @staticmethod
    def registers(j: JointConfig, rsense: float) -> list[tuple[int, int]]:
        i_full = 0.325 / rsense / math.sqrt(2)          # A rms at CS=31, GLOBALSCALER=256
        gs = round(j.run_ma / 1000 / i_full * 256)
        if not 32 <= gs <= 256:
            raise ValueError(f"{j.name}: {j.run_ma} mA not reachable with Rsense {rsense} ohm")
        irun = 31
        ihold = max(0, min(31, round(31 * j.hold_ma / j.run_ma)))
        chop = 0x000100C3 | (TMC.MRES[j.microsteps] << 24) | (1 << 28)  # SpreadCycle, interpolate to 256
        return [
            (TMC.GCONF, 0x00000000),            # SpreadCycle (full torque); bit2 = StealthChop (quiet)
            (TMC.GLOBALSCALER, gs % 256),       # 0 means 256
            (TMC.IHOLD_IRUN, (6 << 16) | (irun << 8) | ihold),
            (TMC.TPOWERDOWN, 10),               # ~0.2 s after last step -> hold current
            (TMC.CHOPCONF, chop),
        ]

    @staticmethod
    def decode_status(v: int) -> dict:
        return {
            "standstill": bool(v >> 31 & 1), "open_load_b": bool(v >> 30 & 1), "open_load_a": bool(v >> 29 & 1),
            "short_b": bool(v >> 28 & 1), "short_a": bool(v >> 27 & 1),
            "overtemp_warn": bool(v >> 26 & 1), "overtemp": bool(v >> 25 & 1),
            "stallguard": v & 0x3FF, "current_scale": v >> 16 & 0x1F,
        }


# ---------------------------------------------------------------- robot
class Robot:
    def __init__(self, port: str, cfg: RobotConfig | None = None):
        self.cfg = cfg or RobotConfig.parol6()
        self.cfg.validate()
        self.fault: str | None = None
        self.events: list[list[str]] = []
        self._homed_ev = threading.Event()
        self._idle_ev = threading.Event()
        self._last_idle_id = 0
        self._seg_id = 0
        self.link = Link(port, self._on_event)
        info = self.link.cmd("PING")
        if info[:2] != ["PING", "parol-pico"]:
            raise RobotError(f"unexpected device: {info}")
        self.firmware = info[2]
        st = self.status()
        self._cmd_steps = list(st["pos"])  # where the last planned move ends

    # ---- connection ----
    @staticmethod
    def find_port() -> str:
        for p in serial.tools.list_ports.comports():
            if "PAROL-Pico" in (p.product or "") or "PAROL-Pico" in (p.description or ""):
                return p.device
        raise RobotError("PAROL-Pico not found on USB (check cable, `ls /dev/ttyACM*`)")

    @classmethod
    def connect(cls, port: str | None = None, cfg: RobotConfig | None = None) -> "Robot":
        return cls(port or cls.find_port(), cfg)

    def close(self):
        self.link.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        try:
            self.stop()
        except RobotError:
            pass
        self.close()

    # ---- events from the Pico ----
    def _on_event(self, ev: list[str]):
        self.events.append(ev)
        kind = ev[0]
        if kind in ("ESTOP", "LIMIT", "OVERSPEED", "HOMEFAIL", "DISCONNECTED", "REBOOT"):
            self.fault = " ".join(ev)
            self._homed_ev.set()
            self._idle_ev.set()
        elif kind == "HOMED":
            self._homed_ev.set()
        elif kind == "IDLE":
            self._last_idle_id = int(ev[1])
            self._idle_ev.set()

    def _check_fault(self):
        if self.fault:
            raise RobotFault(self.fault)

    # ---- basic commands ----
    def status(self) -> dict:
        r = self.link.cmd("STAT")
        kv = dict(x.split("=", 1) for x in r[2:])
        return {
            "state": r[1],
            "homed": int(kv["homed"], 16),
            "limits": int(kv["lim"], 16),
            "power": kv["pwr"] == "1",
            "queue_free": int(kv["qfree"]),
            "pos": [int(x) for x in kv["pos"].split(",")],
        }

    def joints(self) -> list[float]:
        """Current joint angles (deg) as counted by the Pico."""
        return [j.steps_to_deg(s) for j, s in zip(self.cfg.joints, self.status()["pos"])]

    def enable(self):
        self.link.cmd("EN 1")

    def disable(self):
        """Removes holding torque: the arm WILL sag. Support it first."""
        self.link.cmd("EN 0")

    def stop(self):
        self.link.cmd("STOP")
        self._cmd_steps = self.status()["pos"]

    def reset(self):
        """Clear FAULT / ESTOP (needs motor power back). Homing is lost after an E-stop."""
        self.link.cmd("RESET")
        time.sleep(0.01)
        st = self.status()
        if st["state"] not in ("IDLE", "RUN"):
            raise RobotFault(f"reset did not clear the fault (state {st['state']})")
        self.fault = None
        self._cmd_steps = st["pos"]

    # ---- drivers ----
    def check_drivers(self) -> list[str]:
        """Reads the TMC5160 version register of each driver -> tests the SPI daisy chain."""
        problems = []
        for i, j in enumerate(self.cfg.joints):
            v = int(self.link.cmd(f"TMCR {i} {TMC.IOIN:#x}")[1], 16)
            if v >> 24 != 0x30:
                problems.append(f"{j.name}: no TMC5160 answer (IOIN={v:#010x}) - check SPI chain / VIO / 24 V")
        return problems

    def setup_drivers(self):
        problems = self.check_drivers()
        if problems:
            raise RobotError("; ".join(problems))
        for i, j in enumerate(self.cfg.joints):
            for reg, val in TMC.registers(j, self.cfg.rsense_ohm):
                self.link.cmd(f"TMCW {i} {reg:#x} {val:#x}")
            back = int(self.link.cmd(f"TMCR {i} {TMC.CHOPCONF:#x}")[1], 16)
            want = TMC.registers(j, self.cfg.rsense_ohm)[-1][1]
            if back != want:
                raise RobotError(f"{j.name}: CHOPCONF readback {back:#x} != {want:#x}")

    def driver_status(self, joint: int) -> dict:
        return TMC.decode_status(int(self.link.cmd(f"TMCR {joint} {TMC.DRV_STATUS:#x}")[1], 16))

    # ---- homing ----
    def home(self, joints: list[int] | None = None, timeout_extra: float = 5.0):
        self._check_fault()
        for i in joints if joints is not None else self.cfg.home_order:
            j = self.cfg.joints[i]
            rate = max(1, round(j.home_vel * j.steps_per_deg))
            back = round(j.backoff_deg * j.steps_per_deg)
            travel = round((j.max_deg - j.min_deg + 20) * j.steps_per_deg)
            self._homed_ev.clear()
            self.link.cmd(f"HOME {i} {j.home_dir} {rate} {back} {travel}")
            if not self._homed_ev.wait(travel / rate + timeout_extra):
                self.stop()
                raise RobotFault(f"{j.name}: homing timeout")
            self._check_fault()
        self._cmd_steps = self.status()["pos"]

    # ---- motion ----
    def move_joints(self, target_deg: list[float], speed: float = 1.0, wait: bool = True):
        """Synchronized joint move. speed scales max velocity (and acceleration^2)."""
        self._check_fault()
        if len(target_deg) != 6:
            raise ValueError("need 6 joint angles")
        st = self.status()
        if st["homed"] != 0x3F:
            raise RobotError(f"not homed (mask {st['homed']:#04x}) - run home() first")
        for v, j in zip(target_deg, self.cfg.joints):
            if not j.min_deg <= v <= j.max_deg:
                raise ValueError(f"{j.name}: {v:.2f} deg outside [{j.min_deg}, {j.max_deg}]")

        start = [j.steps_to_deg(s) for j, s in zip(self.cfg.joints, self._cmd_steps)]
        points = plan_trapezoid(start, target_deg, self.cfg, speed)
        segs, prev = [], list(self._cmd_steps)
        for p in points:
            steps = [j.deg_to_steps(a) for j, a in zip(self.cfg.joints, p)]
            if max(abs(a - b) for a, b in zip(steps, prev)) > SEG_US // TICK_US:
                raise RobotError("planner produced a segment above the step-rate limit")
            segs.append(steps)
            prev = steps
        if not segs:
            return
        self._cmd_steps = segs[-1]
        self._stream(segs)
        if wait:
            self.wait_idle()

    def jog(self, joint: int, delta_deg: float, speed: float = 0.3):
        cur = [j.steps_to_deg(s) for j, s in zip(self.cfg.joints, self._cmd_steps)]
        cur[joint] += delta_deg
        self.move_joints(cur, speed)

    def _stream(self, segs: list[list[int]]):
        self._idle_ev.clear()
        for steps in segs:
            self._seg_id += 1
            line = f"SEG {self._seg_id} {SEG_US} " + " ".join(map(str, steps))
            while True:
                self._check_fault()
                try:
                    free = int(self.link.cmd(line)[2])
                    break
                except RobotError as e:
                    if "full" not in str(e):
                        raise
                    time.sleep(SEG_US / 1e6 * 4)
            if free < 8:  # keep ~1.2 s buffered, let the Pico drain a bit
                time.sleep(SEG_US / 1e6 * (8 - free))
        self._last_sent = self._seg_id

    def wait_idle(self, timeout: float = 120.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self._check_fault()
            if self._last_idle_id >= getattr(self, "_last_sent", 0) and self.status()["state"] == "IDLE":
                return
            self._idle_ev.wait(0.05)
            self._idle_ev.clear()
        raise RobotError("timeout waiting for motion to finish")

    def standby(self, speed: float = 0.5):
        self.move_joints(self.cfg.standby, speed)
