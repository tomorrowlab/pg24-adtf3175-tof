#!/usr/bin/env python3
"""Drive the car a set distance and stop.

    tools/pi run python3 move.py 0.2          # forward 20 cm
    tools/pi run python3 move.py -0.2         # back 20 cm
    tools/pi run python3 move.py 0.2 -0.2     # forward, then back
    tools/pi run python3 move.py --turns 1    # one wheel revolution
    tools/pi run python3 move.py --wheel left 0.1     # only the left wheel
    tools/pi run python3 move.py --radius 0.5 0.3     # 30 cm of a 0.5 m left turn
    tools/pi run python3 move.py --radius -0.5 0.3    # the same to the right
    tools/pi run python3 move.py --radius 0.5 -0.3    # back along the left turn
    tools/pi run python3 move.py --speeds 0.03 0.05 0.3   # left/right wheel speeds

Arc distances are along the middle of the driven (front) axle; --speed is
then the outer wheel's.  --radius 0 spins on the spot, each wheel covering
the distance.  The radius is to the middle of the front axle, positive to
the left.  The rear wheels are fixed, so the car skid-steers and the true
radius comes out larger than asked; --track lets you dial in an effective
track that makes it come out right.
"""

import argparse
import math

import smbus2

from tof_utils.hardware import Drivetrain, MotorBus
from tof_utils.scissor import CarGeometry


def main() -> int:
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("moves", type=float, nargs="+", help="signed distances, in order")
    ap.add_argument("--turns", action="store_true",
                    help="distances are wheel revolutions, not metres")
    ap.add_argument("--speed", type=float, default=0.05, help="m/s")
    steer = ap.add_mutually_exclusive_group()
    steer.add_argument("--wheel", choices=("left", "right", "a", "b"),
                       help="turn only this wheel; the other holds in place")
    steer.add_argument("--radius", type=float,
                       help="m to the turn centre, + = left; 0 spins on the spot")
    steer.add_argument("--speeds", type=float, nargs=2, metavar=("LEFT", "RIGHT"),
                       help="m/s for each wheel (a negative one turns backwards)")
    ap.add_argument("--track", type=float, default=CarGeometry().track,
                    help="m between the driven wheels, for --radius")
    ap.add_argument("--i2c-bus", type=int, default=2)
    args = ap.parse_args()

    bus = MotorBus(bus=smbus2.SMBus(args.i2c_bus))
    sides = bus.wheel_sides                       # side of stepper A, B
    per = math.pi * bus.wheel_diameter if args.turns else 1.0

    speeds = None                                 # by side, for an arc
    if args.speeds:
        speeds = dict(zip(("left", "right"), args.speeds))
    elif args.radius is not None:
        if args.radius == 0:
            speeds = {"left": -args.speed, "right": args.speed}
        else:
            k = args.track / (2 * args.radius)
            scale = args.speed / max(abs(1 - k), abs(1 + k))
            speeds = {"left": scale * (1 - k), "right": scale * (1 + k)}
    wheel = None
    if args.wheel:
        wheel = "ab".index(args.wheel) if args.wheel in "ab" else sides.index(args.wheel)

    bus.start()
    drive = Drivetrain(bus)
    try:
        for m in args.moves:
            if speeds:
                odo = drive.drive_arc(m * per, [speeds[s] for s in sides])
                got = dict(zip(sides, odo))
                print(f"asked {m * per * 1000:+.1f} mm, odometry left "
                      f"{got['left'] * 1000:+.1f} right {got['right'] * 1000:+.1f} mm")
            else:
                done = drive.drive_distance(m * per, args.speed, wheel=wheel)
                print(f"asked {m * per * 1000:+.1f} mm, odometry {done * 1000:+.1f} mm")
    finally:
        bus.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
