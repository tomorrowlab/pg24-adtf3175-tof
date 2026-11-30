#!/usr/bin/env python3
"""Set the LAC actuators' positions, in percent of stroke.

    tools/pi run python3 lac.py 50          # both to 50 %
    tools/pi run python3 lac.py 20 80       # LAC 1 to 20 %, LAC 2 to 80 %
    tools/pi run python3 lac.py - 0         # LAC 1 unchanged, LAC 2 retracted
    tools/pi run python3 lac.py             # print the current targets

The LACs report nothing back, so these are commands, not measured positions.
The board's limit pots clip commands beyond them.
"""

import argparse
import struct

import smbus2

from tof_utils.hardware import REG_LAC_TARGET, STROKE_FULL


def main() -> int:
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("pct", nargs="*", help="percent for LAC 1 [and LAC 2]; '-' leaves one as is")
    ap.add_argument("--i2c-bus", type=int, default=2)
    ap.add_argument("--addr", type=lambda s: int(s, 0), default=0x42)
    args = ap.parse_args()
    if len(args.pct) > 2:
        ap.error("at most two positions")

    with smbus2.SMBus(args.i2c_bus) as bus:
        def targets():
            raw = bytes(bus.read_i2c_block_data(args.addr, REG_LAC_TARGET, 4))
            return list(struct.unpack("<HH", raw))

        if args.pct:
            pct = args.pct if len(args.pct) == 2 else args.pct * 2
            words = targets()
            for i, p in enumerate(pct):
                if p != "-":
                    words[i] = max(0, min(STROKE_FULL, round(float(p) * STROKE_FULL / 100)))
            bus.write_i2c_block_data(args.addr, REG_LAC_TARGET, list(struct.pack("<HH", *words)))
        a, b = targets()
        print(f"LAC 1 {a * 100 / STROKE_FULL:.1f} %   LAC 2 {b * 100 / STROKE_FULL:.1f} %")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
