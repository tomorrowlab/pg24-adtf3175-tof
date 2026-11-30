#!/usr/bin/env python3
"""Measure the leg linkage with the camera: LAC percent -> ride height.

The camera is fixed to the chassis, so a full-floor plane fit gives the
chassis' height and roll.  With the car parked on flat, clear floor:

  1. both LACs step together through ``--points``; the sensor height at each
     gives the leg height curve;
  2. one LAC high and the other low, then swapped: the roll sign says which
     side LAC 1 drives, and its size the effective roll lever.

Writes lac_calib.npz for obstacle_drive.py, and puts the LACs back where they
were.  The steppers aren't touched.

    tools/pi run python3 lac_sweep.py
"""

from __future__ import annotations

import argparse
import math
import time

import numpy as np
import smbus2

from tof_utils import AcqConfig, GroundFrame, acquire
from tof_utils.hardware import MotorBus
from tof_utils.scissor import CarGeometry, LacMap

OUT_PATH = "lac_calib.npz"


def settle(acq, bus, pct, *, timeout, tol_mm=1.0, tol_deg=0.1):
    """Command ``pct`` (LAC 1, LAC 2) and fit the floor until two fits in a row
    agree.  Returns the last fit's diagnostics."""
    bus.set_lac_percent(pct)
    acq.cloud()                                  # may predate the command
    t0, last = time.monotonic(), None
    while True:
        m = GroundFrame.fit(acq.cloud()).meta
        if last is not None and (abs(m["height_m"] - last["height_m"]) * 1000 < tol_mm
                                 and abs(m["roll_deg"] - last["roll_deg"]) < tol_deg):
            return m
        if time.monotonic() - t0 > timeout:
            print(f"    (not settled after {timeout:.0f} s; using the last fit)")
            return m
        last = m


def main() -> int:
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--points", type=float, nargs="+", default=[40, 55, 70, 85, 100],
                    help="LAC percentages for the both-sides sweep")
    ap.add_argument("--timeout", type=float, default=20.0, help="s to wait per point")
    ap.add_argument("--frames", type=int, default=5, help="frames merged per fit")
    ap.add_argument("--ip", default="aditof")
    ap.add_argument("--i2c-bus", type=int, default=2)
    args = ap.parse_args()

    geom = CarGeometry()
    pts = sorted(args.points)
    lo, hi = pts[0], pts[-1]
    bus = MotorBus(bus=smbus2.SMBus(args.i2c_bus))
    original = bus.lac_percent()
    print(f"LACs start at {original[0]:.1f} / {original[1]:.1f} %")

    _first, acq = acquire(AcqConfig(ip=args.ip, frames=args.frames))
    try:
        print("\n  LAC %   height mm   roll deg   pitch deg   fit rms mm")
        heights, rolls = [], []
        for u in pts:
            m = settle(acq, bus, (u, u), timeout=args.timeout)
            heights.append(m["height_m"])
            rolls.append(m["roll_deg"])
            print(f"  {u:5.1f}   {m['height_m'] * 1000:8.1f}   {m['roll_deg']:+7.2f}"
                  f"   {m['pitch_deg']:8.2f}   {m['rms_mm']:6.2f}")

        print("\n  LAC 1/2 %      height mm   roll deg")
        diff = {}
        for pair in ((hi, lo), (lo, hi)):
            m = settle(acq, bus, pair, timeout=args.timeout)
            diff[pair] = m
            print(f"  {pair[0]:5.1f}/{pair[1]:<5.1f}   {m['height_m'] * 1000:8.1f}"
                  f"   {m['roll_deg']:+7.2f}")
    finally:
        bus.set_lac_percent(original)
        acq.close()

    h = np.array(heights) - heights[0]
    if np.any(np.diff(h) <= 0):
        print("\nwarning: height isn't increasing with LAC percent -- check the "
              "fits above before trusting the map")

    # Roll is positive with the right side down: LAC 1 high doing that means
    # LAC 1 lifts the left side.
    r_hi = diff[(hi, lo)]["roll_deg"]
    r_lo = diff[(lo, hi)]["roll_deg"]
    sides = ("left", "right") if r_hi - r_lo > 0 else ("right", "left")
    span = h[-1] - h[0]
    roll = math.radians(abs(r_hi - r_lo) / 2)
    lever = span / math.tan(roll) if roll > 1e-4 else geom.track
    print(f"\nLAC 1 drives the {sides[0]} side; leg travel {span * 1000:.1f} mm over "
          f"{lo:.0f}-{hi:.0f} %; roll lever {lever * 1000:.0f} mm "
          f"(track {geom.track * 1000:.0f} mm)")
    # The chassis is taken to be level with both LACs equal, so whatever roll
    # the camera reads there is its mounting roll.
    level_roll = float(np.mean(rolls))
    print(f"camera reads {level_roll:+.2f} deg of roll with the chassis level")

    LacMap(pct=np.array(pts), height=h, lac_sides=sides, roll_lever=lever,
           level_roll_deg=level_roll,
           source=f"lac_sweep {time.strftime('%Y-%m-%d %H:%M')}").save(OUT_PATH)
    print(f"wrote {OUT_PATH}; LACs back to {original[0]:.1f} / {original[1]:.1f} %")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
