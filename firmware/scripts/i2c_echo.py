"""Pi-side check of the firmware's I2C link.

Writes random blocks into the scratch registers (0x80-0xff) and reads them back, using the same
smbus2 block calls as tof_utils.hardware.MotorBus. Run on the Pi:

    tools/pi run python3 firmware/scripts/i2c_echo.py
"""

import argparse
import os
import random

from smbus2 import SMBus

SCRATCH = 0x80          # firmware/src/regs.rs

ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
ap.add_argument("--bus", type=int, default=2, help="I2C bus (default 2: GPIO12/13)")
ap.add_argument("--addr", type=lambda s: int(s, 0), default=0x42)
ap.add_argument("-n", type=int, default=500, help="round trips")
args = ap.parse_args()

bad = 0
with SMBus(args.bus) as bus:
    for _ in range(args.n):
        n = random.randint(1, 32)
        reg = random.randint(SCRATCH, 256 - n)
        data = list(os.urandom(n))
        bus.write_i2c_block_data(args.addr, reg, data)
        back = bus.read_i2c_block_data(args.addr, reg, n)
        if back != data:
            bad += 1
            print(f"mismatch @ {reg:#04x}: wrote {bytes(data).hex()} read {bytes(back).hex()}")
print(f"{args.n - bad}/{args.n} round trips matched")
raise SystemExit(bad != 0)
