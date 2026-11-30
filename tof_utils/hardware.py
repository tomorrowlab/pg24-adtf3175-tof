"""Hardware interface to the motion microcontroller.

The Pico 2 on the Pi's hat (``firmware/``) runs the two wheel steppers and the
Actuonix LAC suspension actuators; the Pi talks to it over I2C at 0x42.  This
module is the Pi-side view: :class:`MotorBus` speaks the firmware's register
map (``firmware/README.md``) in SI units, and :class:`Drivetrain` and
:class:`Suspension` sit on top.

`MotorBus` with ``bus=None`` (the default) runs in simulation: odometry is
integrated from the last commanded speed, actuators slew toward their targets.

Things the firmware does that the caller has to respect:

* **Drive watchdog.** If no speed is written for ``timeout_ms`` while a wheel
  is commanded to move, the MCU ramps the wheels to a stop.  Call
  :meth:`Drivetrain.feed` (or ``set_speed``) every loop iteration.
* **Open loop.** Odometry counts steps sent, not wheel motion; a stalled or
  slipping wheel isn't seen.  The LACs report nothing back, so
  :meth:`MotorBus.suspension` returns the commanded positions.
"""

from __future__ import annotations

import math
import struct
import time
from dataclasses import dataclass, field

from .terrain import WHEELS

# --- I2C register map: firmware/src/regs.rs (little-endian) ---------------- #
REG_ID = 0x02                # r   b"PG"
REG_LAC_TARGET = 0x30        # rw  u16[2], 0..10000 = 0..100 % of stroke
REG_LAC_CTRL = 0x3E          # rw  bit0 = LAC power (GP22)
REG_STEP_TARGET = 0x50       # rw  i16[2], steps/s
REG_STEP_ACCEL = 0x54        # rw  u16[2], steps/s^2
REG_STEP_SPEED = 0x58        # r   i16[2], steps/s
REG_STEP_ODO = 0x60          # r   i32[2], steps
REG_STEP_CTRL = 0x70         # rw  bit0/1 enable A/B, bit2 awake, bits 8..10 microstep
REG_STEP_STATUS = 0x72       # r   bit0/1 ready, bit2/3 moving, bit4 watchdog tripped
REG_STEP_ZERO = 0x74         # rw  bit0/1 zero odometer A/B
REG_STEP_TIMEOUT = 0x76      # rw  u16 ms, 0 = off

STROKE_FULL = 10000
_MICROSTEP_CODE = {1: 0, 2: 1, 4: 2, 8: 3, 16: 4}
_I16_MAX = 0x7FFF

_WHEEL_ORDER = list(WHEELS)          # (front,left) (front,right) (rear,left) (rear,right)


@dataclass
class MotorBus:
    """I2C transport to the motion MCU.

    Args:
        bus: an ``smbus2.SMBus``-like object, or None to simulate.
        addr: 7-bit I2C address of the MCU.
        wheel_diameter: m.
        steps_per_rev: full steps per motor revolution.
        microstep: 1, 2, 4, 8 or 16.
        invert: per stepper (A, B), reverse its direction so that positive
            speed drives the car forward.
        wheel_sides: which side of the car steppers A and B drive.
        accel: m/s^2, the ramp the MCU applies to speed changes.
        timeout_ms: the drive watchdog; 0 disables it.
        actuator_travel: m, the LACs' full stroke; positions are given as
            +/- travel/2 about mid-stroke.
        lac_wheels: which wheel each LAC channel (1, 2) lifts.
    """

    addr: int = 0x42
    bus: object = None
    wheel_diameter: float = 0.065
    steps_per_rev: int = 200
    microstep: int = 16
    invert: tuple = (True, False)          # A is mounted mirrored
    wheel_sides: tuple = ("right", "left")
    accel: float = 0.2
    timeout_ms: int = 1000
    actuator_travel: float = 0.05
    lac_wheels: tuple = (("front", "left"), ("front", "right"))
    actuator_slew: float = 0.02          # m/s, sim actuator speed

    _sim_odo_m: list = field(default_factory=lambda: [0.0, 0.0], init=False)
    _sim_speed: list = field(default_factory=lambda: [0.0, 0.0], init=False)
    _sim_ext: dict = field(default_factory=dict, init=False)
    _target: dict = field(default_factory=dict, init=False)
    _t_last: float = field(default_factory=time.monotonic, init=False)
    _speed_words: bytes = field(default=b"\0\0\0\0", init=False)

    def __post_init__(self):
        if self.microstep not in _MICROSTEP_CODE:
            raise ValueError(f"microstep must be one of {sorted(_MICROSTEP_CODE)}")
        self._sim_ext = {w: 0.0 for w in _WHEEL_ORDER}
        self._target = {w: 0.0 for w in _WHEEL_ORDER}

    @property
    def steps_per_m(self) -> float:
        return self.steps_per_rev * self.microstep / (math.pi * self.wheel_diameter)

    # --- low level ---------------------------------------------------------- #
    def _write(self, reg: int, data: bytes) -> None:
        if self.bus is not None:
            self.bus.write_i2c_block_data(self.addr, reg, list(data))

    def _read(self, reg: int, n: int) -> bytes:
        return bytes(self.bus.read_i2c_block_data(self.addr, reg, n))

    # --- sim time base ----------------------------------------------------- #
    def _sim_tick(self):
        now = time.monotonic()
        dt = now - self._t_last
        self._t_last = now
        for i in (0, 1):
            self._sim_odo_m[i] += self._sim_speed[i] * dt
        step = self.actuator_slew * dt
        for w in _WHEEL_ORDER:
            err = self._target[w] - self._sim_ext[w]
            self._sim_ext[w] += max(-step, min(step, err))

    # --- operations ------------------------------------------------------------ #
    def start(self) -> None:
        """Check the MCU is there, then wake and enable both drivers, set the
        microstep mode, ramp and watchdog, and zero odometry.  The actuators
        stay where they are (`Suspension.home()` centres them)."""
        self._target = {w: 0.0 for w in _WHEEL_ORDER}
        if self.bus is None:
            self._sim_odo_m = [0.0, 0.0]
            return
        ident = self._read(REG_ID, 2)
        if ident != b"PG":
            raise RuntimeError(f"no motion MCU at {self.addr:#x} (ID {ident!r})")
        self._write(REG_STEP_TARGET, b"\0\0\0\0")
        self.set_accels(self.accel, self.accel)
        self._write(REG_STEP_TIMEOUT, struct.pack("<H", self.timeout_ms))
        self._write(REG_STEP_ZERO, struct.pack("<H", 0b11))
        ctrl = 0b011 | 0b100 | (_MICROSTEP_CODE[self.microstep] << 8)
        self._write(REG_STEP_CTRL, struct.pack("<H", ctrl))
        # Leave the actuators where they are: adopt the MCU's current targets.
        n = len(self.lac_wheels)
        words = struct.unpack(f"<{n}H", self._read(REG_LAC_TARGET, 2 * n))
        for w, word in zip(self.lac_wheels, words):
            self._target[w] = (word / STROKE_FULL - 0.5) * self.actuator_travel
        self._write(REG_LAC_CTRL, struct.pack("<H", 1))

    def shutdown(self) -> None:
        """Stop the wheels and put the drivers to sleep (no holding current).
        The LACs keep their last position."""
        self.set_drive_speed(0.0)
        self._write(REG_STEP_CTRL, struct.pack("<H", _MICROSTEP_CODE[self.microstep] << 8))

    def set_accels(self, a: float, b: float) -> None:
        """The MCU's speed ramp for steppers A and B, m/s^2 (`accel` is the
        usual value for both)."""
        words = [max(1, min(round(x * self.steps_per_m), 0xFFFF)) for x in (a, b)]
        self._write(REG_STEP_ACCEL, struct.pack("<HH", *words))

    def set_drive_speed(self, m_s: float) -> None:
        """Both wheels at `m_s` (signed); also feeds the watchdog."""
        self.set_wheel_speeds(m_s, m_s)

    def set_wheel_speeds(self, a: float, b: float) -> None:
        """Steppers A and B at their own speeds, m/s (signed, + = forward);
        also feeds the watchdog."""
        steps = [max(-_I16_MAX, min(_I16_MAX, round(v * self.steps_per_m))) for v in (a, b)]
        words = [-n if inv else n for n, inv in zip(steps, self.invert)]
        self._speed_words = struct.pack("<hh", *words)
        self._write(REG_STEP_TARGET, self._speed_words)
        if self.bus is None:
            self._sim_tick()
            self._sim_speed = [n / self.steps_per_m for n in steps]

    def feed(self) -> None:
        """Re-send the last speed so the drive watchdog doesn't stop the car."""
        self._write(REG_STEP_TARGET, self._speed_words)

    def odometry_m(self) -> float:
        """Distance travelled since start(), the mean of both wheels."""
        return sum(self.wheel_odometry_m()) / 2

    def wheel_odometry_m(self) -> tuple:
        """Distance each wheel (A, B) has turned since start(), m."""
        if self.bus is None:
            self._sim_tick()
            return tuple(self._sim_odo_m)
        odo = struct.unpack("<ii", self._read(REG_STEP_ODO, 8))
        return tuple((-o if inv else o) / self.steps_per_m for o, inv in zip(odo, self.invert))

    def status(self) -> dict:
        """Driver state from STEP_STATUS; the sim is always ready."""
        if self.bus is None:
            return {"ready": (True, True), "moving": tuple(x != 0 for x in self._sim_speed),
                    "timed_out": False}
        s = struct.unpack("<H", self._read(REG_STEP_STATUS, 2))[0]
        return {"ready": (bool(s & 1), bool(s & 2)),
                "moving": (bool(s & 4), bool(s & 8)),
                "timed_out": bool(s & 16)}

    def set_suspension(self, ext_by_wheel: dict) -> None:
        """`ext_by_wheel`: {(axle, side): metres from mid-travel}.  None or a
        missing wheel holds its last target; wheels without a LAC are ignored."""
        half = self.actuator_travel / 2
        for w in _WHEEL_ORDER:
            e = ext_by_wheel.get(w)
            if e is not None:
                self._target[w] = max(-half, min(half, e))
        words = []
        for w in self.lac_wheels:
            frac = self._target[w] / self.actuator_travel + 0.5
            words.append(max(0, min(STROKE_FULL, round(frac * STROKE_FULL))))
        self._write(REG_LAC_TARGET, struct.pack(f"<{len(words)}H", *words))

    def set_lac_percent(self, pct) -> None:
        """Raw LAC targets, percent of stroke, in channel order (LAC 1, LAC 2).
        For callers that model the linkage themselves (`tof_utils.scissor`);
        bypasses the per-wheel targets of :meth:`set_suspension`."""
        words = [max(0, min(STROKE_FULL, round(p * STROKE_FULL / 100))) for p in pct]
        self._lac_pct = [w * 100 / STROKE_FULL for w in words]
        self._write(REG_LAC_TARGET, struct.pack(f"<{len(words)}H", *words))

    def lac_percent(self) -> list:
        """The LAC targets in percent, read back from the MCU (the commands,
        not measured positions)."""
        if self.bus is None:
            return list(getattr(self, "_lac_pct", [50.0, 50.0]))
        words = struct.unpack("<HH", self._read(REG_LAC_TARGET, 4))
        return [w * 100 / STROKE_FULL for w in words]

    def suspension(self) -> dict:
        """Actuator positions, m from mid-travel.  The LACs don't report
        position, so on hardware these are the commanded targets (wheels
        without a LAC read 0)."""
        if self.bus is None:
            self._sim_tick()
            return dict(self._sim_ext)
        return {w: (self._target[w] if w in self.lac_wheels else 0.0)
                for w in _WHEEL_ORDER}


class Drivetrain:
    """Forward motion, in terms the control loop cares about."""

    def __init__(self, bus: MotorBus):
        self.bus = bus
        self._target = 0.0

    def set_speed(self, m_s: float) -> None:
        self._target = m_s
        self.bus.set_drive_speed(m_s)

    def set_speeds(self, by_side: dict) -> None:
        """Each wheel at its own speed, m/s by side ({"left": .., "right": ..});
        also feeds the watchdog."""
        self._target = (by_side["left"] + by_side["right"]) / 2
        self.bus.set_wheel_speeds(*(by_side[side] for side in self.bus.wheel_sides))

    def feed(self) -> None:
        """Call every loop iteration: keeps the MCU's drive watchdog fed."""
        self.bus.feed()

    def stop(self) -> None:
        self.set_speed(0.0)

    def drive_distance(self, metres: float, m_s: float = 0.05, wheel=None) -> float:
        """Drive `metres` (signed) and stop, blocking; returns the distance
        odometry says was covered.

        `wheel` 0 or 1 turns only stepper A or B (the other holds) and
        measures that wheel; None drives both."""
        if wheel is None:
            return sum(self.drive_arc(metres, (m_s, m_s))) / 2
        speeds = [0.0, 0.0]
        speeds[wheel] = m_s
        return self.drive_arc(metres / 2, speeds)[wheel]   # the axle middle goes half as far

    def drive_arc(self, metres: float, speeds) -> tuple:
        """Run steppers A and B at `speeds` (m/s; a negative one runs
        backwards) until the middle of the driven axle has covered `metres`
        (signed: negative retraces the arc backwards), and stop, blocking.
        With the speeds equal and opposite the middle doesn't move, so
        `metres` is then each wheel's travel.  Returns the distance each wheel
        covered, (A, B).

        Built from speed commands.  Each wheel's ramp is scaled to its speed so
        the ratio, and with it the arc, holds while speeding up and braking;
        the faster wheel decides when to start braking, so it lands within a
        few microsteps."""
        sign = 1.0 if metres >= 0 else -1.0
        v = [sign * x for x in speeds]
        k = 0 if abs(v[0]) >= abs(v[1]) else 1          # the faster wheel
        vk = abs(v[k])
        if vk == 0:
            return (0.0, 0.0)
        mid = (v[0] + v[1]) / 2
        travel = abs(metres) * (vk / abs(mid) if abs(mid) > 1e-9 else 1.0)
        # Too short to reach full speed and brake again: lower the peak so
        # the first half speeds up and the second half brakes.
        peak = math.sqrt(self.bus.accel * travel)
        if vk > peak:
            v = [x * peak / vk for x in v]
            vk = peak
        brake = vk * vk / (2 * self.bus.accel)
        start = self.bus.wheel_odometry_m()
        dk = 1.0 if v[k] > 0 else -1.0
        self.bus.set_accels(*(self.bus.accel * abs(x) / vk for x in v))
        self.bus.set_wheel_speeds(*v)
        self._target = mid
        try:
            while dk * (self.bus.wheel_odometry_m()[k] - start[k]) < travel - brake:
                self.feed()
                time.sleep(0.005)
        finally:
            self.stop()
        while any(self.bus.status()["moving"]):
            time.sleep(0.02)
        self.bus.set_accels(self.bus.accel, self.bus.accel)
        return tuple(e - s0 for e, s0 in zip(self.bus.wheel_odometry_m(), start))

    @property
    def speed(self) -> float:
        return self._target

    def odometry(self) -> float:
        """Cumulative distance travelled, metres."""
        return self.bus.odometry_m()


class Suspension:
    """Per-wheel actuator commands, clamped to travel.  The LACs do their own
    closed-loop positioning; this just forwards targets."""

    def __init__(self, bus: MotorBus):
        self.bus = bus
        self.travel = bus.actuator_travel

    def home(self) -> None:
        """Centre every actuator."""
        self.bus.set_suspension({w: 0.0 for w in _WHEEL_ORDER})

    def set_targets(self, ext_by_wheel: dict) -> None:
        self.bus.set_suspension(ext_by_wheel)

    def positions(self) -> dict:
        return self.bus.suspension()
