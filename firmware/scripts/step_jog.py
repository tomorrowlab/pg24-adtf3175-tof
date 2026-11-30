#!/usr/bin/env python3
"""Run one wheel stepper at a fixed speed for a while, then stop.

Feeds the drive watchdog while it runs and prints speed and odometry. Leaves
the driver enabled and awake afterwards unless --sleep is given.

    tools/pi run python3 firmware/scripts/step_jog.py --motor 0 --speed 200 --seconds 2
"""

import argparse
import struct
import time

from smbus2 import SMBus, i2c_msg

STEP_TARGET_SPEED = 0x50
STEP_ACCEL = 0x54
STEP_SPEED = 0x58
STEP_ODO = 0x60
STEP_CTRL = 0x70
STEP_STATUS = 0x72


def write(bus, addr, reg, data):
    bus.i2c_rdwr(i2c_msg.write(addr, bytes([reg]) + data))


def read(bus, addr, reg, n):
    w, r = i2c_msg.write(addr, [reg]), i2c_msg.read(addr, n)
    bus.i2c_rdwr(w, r)
    return bytes(r)


def state(bus, addr, m):
    speed = struct.unpack("<h", read(bus, addr, STEP_SPEED + 2 * m, 2))[0]
    odo = struct.unpack("<i", read(bus, addr, STEP_ODO + 4 * m, 4))[0]
    status = struct.unpack("<H", read(bus, addr, STEP_STATUS, 2))[0]
    return speed, odo, status


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--bus", type=int, default=2)
    ap.add_argument("--addr", type=lambda s: int(s, 0), default=0x42)
    ap.add_argument("--motor", type=int, choices=(0, 1), default=0)
    ap.add_argument("--speed", type=int, default=200, help="steps/s, signed")
    ap.add_argument("--accel", type=int, default=800, help="steps/s^2")
    ap.add_argument("--seconds", type=float, default=2.0)
    ap.add_argument("--microstep", type=int, default=0, help="0 full .. 4 1/16")
    ap.add_argument("--sleep", action="store_true", help="put the drivers to sleep when done")
    args = ap.parse_args()
    m = args.motor

    with SMBus(args.bus) as bus:
        ident = read(bus, args.addr, 0x02, 2)
        assert ident == b"PG", f"unexpected ID {ident!r}"

        ctrl = (1 << m) | (1 << 2) | (args.microstep << 8)
        write(bus, args.addr, STEP_CTRL, struct.pack("<H", ctrl))
        write(bus, args.addr, STEP_ACCEL + 2 * m, struct.pack("<H", args.accel))
        time.sleep(0.01)

        speeds = [0, 0]
        speeds[m] = args.speed
        cmd = struct.pack("<hh", *speeds)
        stop = struct.pack("<hh", 0, 0)
        t0 = time.monotonic()
        try:
            while time.monotonic() - t0 < args.seconds:
                write(bus, args.addr, STEP_TARGET_SPEED, cmd)
                speed, odo, status = state(bus, args.addr, m)
                print(f"{time.monotonic() - t0:5.2f}s  speed {speed:6d}  odo {odo:7d}  status {status:#06x}")
                time.sleep(0.1)
        finally:
            write(bus, args.addr, STEP_TARGET_SPEED, stop)
        while True:
            time.sleep(0.1)
            speed, odo, status = state(bus, args.addr, m)
            if speed == 0:
                break
        print(f"stopped: odo {odo}  status {status:#06x}")
        if args.sleep:
            write(bus, args.addr, STEP_CTRL, struct.pack("<H", args.microstep << 8))


if __name__ == "__main__":
    main()
