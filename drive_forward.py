#!/usr/bin/env python3
"""DRAFT control loop: drive forward, keep mapping the ground, level the wheels.

`tof_utils.hardware.MotorBus` talks to the Pico motion MCU over I2C, or
simulates odometry and actuators when no bus is given.  This file shows how
the pieces fit:

    acquire a cloud  ->  transform to the ground frame  ->  sample the wheel
    strips  ->  fold into a travel-frame TerrainMap  ->  ask the leveling
    policy for actuator targets  ->  send them to the motion MCU.

Run it now, no camera or MCU needed:

    python drive_forward.py --dry-run                 # scripted terrain
    python drive_forward.py --dry-run --plot out.png

With hardware (camera, MCU on the Pi's i2c-2):

    python drive_forward.py --i2c --distance 3.0 --speed 0.05
"""

from __future__ import annotations

import argparse
import sys
import time

import numpy as np

from tof_utils import (
    AcqConfig,
    GroundFrame,
    RobotGeometry,
    TerrainMap,
    acquire,
    detect_x_span,
    wheel_profiles,
)
from tof_utils.control import Leveler, LevelingParams, obstacle_under
from tof_utils.hardware import Drivetrain, MotorBus, Suspension

CALIB_PATH = "ground_calib.npz"


# --------------------------------------------------------------------------- #
# Cloud sources -- the real one and a hardware-free stand-in                  #
# --------------------------------------------------------------------------- #

class CameraSource:
    """Wraps the acquisition subprocess; .cloud() blocks for the next frame."""

    def __init__(self, cfg: AcqConfig):
        self._first, self._acq = acquire(cfg, "capture")

    def cloud(self):
        if self._first is not None:
            c, self._first = self._first, None
            return c
        return self._acq.cloud()

    def close(self):
        self._acq.close()


class ScriptedSource:
    """Emits ground-frame clouds of a scripted world as the (simulated) robot
    advances.  Pair with an identity GroundFrame."""

    def __init__(self, geom: RobotGeometry, bus: MotorBus, world_z,
                 x=(0.10, 1.20), n=25000, noise_m=0.004, seed=0):
        self.geom, self.bus, self.world_z = geom, bus, world_z
        self.x, self.n, self.noise = x, n, noise_m
        self.rng = np.random.default_rng(seed)

    def cloud(self):
        s = self.bus.odometry_m()
        x = self.rng.uniform(*self.x, self.n)
        y = self.rng.uniform(-0.6 * self.geom.track - self.geom.strip,
                             0.6 * self.geom.track + self.geom.strip, self.n)
        p = s + self.geom.sensor_ahead + x
        z = self.world_z(p) + self.rng.normal(0.0, self.noise, self.n)
        return np.column_stack([x, y, z]).astype(np.float32)

    def close(self):
        pass


def demo_world(p):
    """Flat, a smooth 40 mm hump around 1.5 m, then a gentle 4% up-grade from
    2.6 m.  A rounded feature, not a step."""
    p = np.asarray(p, dtype=float)
    hump = 0.040 * np.exp(-0.5 * ((p - 1.5) / 0.12) ** 2)
    grade = np.clip(p - 2.6, 0.0, None) * 0.04
    return hump + grade


# --------------------------------------------------------------------------- #
# The loop                                                                    #
# --------------------------------------------------------------------------- #

def run(args) -> int:
    geom = RobotGeometry(track=args.track, wheelbase=args.wheelbase,
                         camera_offset=args.camera_offset,
                         sensor_ahead=args.sensor_ahead, strip=args.strip)
    leveler = Leveler(geom, LevelingParams(lookahead_s=args.lookahead, gain=args.gain))
    terrain = TerrainMap(geom, cell=0.02)

    if args.dry_run:
        bus = MotorBus(bus=None)                       # simulated
        ground = GroundFrame(R=np.eye(3), t=np.zeros(3), meta={})
        source = ScriptedSource(geom, bus, demo_world)
        print("dry run: scripted terrain, simulated odometry + actuators\n")
    else:
        bus = MotorBus(addr=args.i2c_addr, bus=_open_i2c(args))
        ground = GroundFrame.load(CALIB_PATH)
        source = CameraSource(AcqConfig(ip=args.ip, frames=args.frames))

    bus.start()
    drive, susp = Drivetrain(bus), Suspension(bus)
    susp.home()
    drive.set_speed(args.speed)

    z_clip = 0.20
    print("  odo    FL    FR    RL    RR   (actuator target, mm)")
    s = 0.0
    try:
        while s < args.distance:
            cloud_g = ground.to_ground(source.cloud())

            lo, hi = detect_x_span(cloud_g, geom, z_clip)
            profs = wheel_profiles(cloud_g, geom, x_min=lo, x_max=hi,
                                   z_clip=z_clip)

            drive.feed()
            s = drive.odometry()
            terrain.observe(s, profs)
            terrain.recenter(s)

            targets, dbg = leveler.update(terrain, s, drive.speed)
            susp.set_targets(targets)

            _report(s, targets, dbg)
            hits = obstacle_under(dbg, threshold=0.015)
            for axle, side, resid in hits:
                print(f"        obstacle under {axle}-{side}: {resid * 1000:+.0f} mm "
                      f"-> actuator {targets[(axle, side)] * 1000:+.0f} mm")

            if not args.dry_run:
                pass          # CameraSource.cloud() already paced the loop
            else:
                time.sleep(args.frames / max(args.fps, 1))
    except KeyboardInterrupt:
        print("\ninterrupted")
    finally:
        bus.shutdown()
        source.close()

    if args.plot:
        _plot_map(terrain, geom, args.plot)
    print(f"\nstopped at odo {s:.2f} m")
    return 0


def _report(s, targets, dbg):
    cells = []
    for w in (("front", "left"), ("front", "right"),
              ("rear", "left"), ("rear", "right")):
        t = targets.get(w)
        cells.append("  --  " if t is None else f"{t * 1000:+5.0f}")
    print(f"{s:5.2f}  " + " ".join(cells))


def _plot_map(terrain, geom, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(figsize=(9, 4))
    for side, colour in (("left", "tab:blue"), ("right", "tab:orange")):
        grid = terrain._coords(side)
        z = terrain._z[side]
        ok = np.isfinite(z)
        ax.plot(grid[ok], z[ok] * 1000, ".-", ms=3, color=colour, label=f"{side} path")
    ax.set_xlabel("travel distance p (m)")
    ax.set_ylabel("ground height (mm)")
    ax.set_title("TerrainMap after the run")
    ax.grid(alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    print(f"wrote {path}")


def _open_i2c(args):
    """Return an smbus2.SMBus-like object, or None to simulate."""
    if not args.i2c:
        return None
    import smbus2                                       # noqa: F401  (optional dep)
    return smbus2.SMBus(args.i2c_bus)


def main() -> int:
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dry-run", action="store_true",
                    help="no camera or MCU: scripted terrain, simulated motion")
    ap.add_argument("--distance", type=float, default=3.0, help="metres to travel")
    ap.add_argument("--speed", type=float, default=0.05, help="drive speed, m/s")
    ap.add_argument("--lookahead", type=float, default=0.4,
                    help="command the ground each wheel reaches this many s ahead")
    ap.add_argument("--gain", type=float, default=1.0,
                    help="fraction of each residual bump the actuator takes out")

    ap.add_argument("--track", type=float, default=0.10)
    ap.add_argument("--wheelbase", type=float, default=0.30)
    ap.add_argument("--camera-offset", type=float, default=0.0)
    ap.add_argument("--sensor-ahead", type=float, default=0.25)
    ap.add_argument("--strip", type=float, default=0.10)

    ap.add_argument("--ip", default="aditof")
    ap.add_argument("--frames", type=int, default=5)
    ap.add_argument("--fps", type=int, default=10, help="dry-run loop pacing only")
    ap.add_argument("--i2c", action="store_true", help="use a real I2C bus")
    ap.add_argument("--i2c-bus", type=int, default=2)
    ap.add_argument("--i2c-addr", type=lambda x: int(x, 0), default=0x42)

    ap.add_argument("--plot", metavar="PATH", help="save the terrain map after the run")
    return run(ap.parse_args())


if __name__ == "__main__":
    raise SystemExit(main())
