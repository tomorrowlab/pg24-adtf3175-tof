# pg24-motion — motion MCU firmware

Rust + [Embassy](https://embassy.dev) firmware for the Raspberry Pi Pico 2
(RP2350A) on the Pi 5's hat. It will drive the motors and suspension
actuators that `tof_utils/hardware.py` talks to. The Pi talks to it as I2C target
**0x42**. It drives the two wheel steppers through A4988 drivers, and two
Actuonix LAC linear actuator boards. Pin assignments are below.

**Hardware status (2026-10-22):** I2C and both steppers are tested on
hardware, full step and 1/16 microstep, with `scripts/step_jog.py`. LAC 1
follows the PWM position command after power-up; LAC 2's channel (GP21)
outputs the same PWM but has no board on it yet. The GP22 power switch isn't
fitted; the LACs are powered by hand for now.

**2026-10-27:** with the final harness, both LACs move (`lac_sweep.py`
calibrated them: LAC 1 lifts the right side). Stepper A drives the right
wheel and is mounted mirrored, so `hardware.py` inverts it; B drives the left.

## Wiring (Pi 5 ↔ Pico 2)

| Function | Pi 5 | Pico 2 |
|---|---|---|
| SWCLK | GPIO11 (pin 23) | SWCLK |
| SWDIO | GPIO8 (pin 24) | SWDIO |
| I2C SDA | GPIO12 — `i2c-2` | GPIO16 — I2C0 SDA |
| I2C SCL | GPIO13 — `i2c-2` | GPIO17 — I2C0 SCL |

Pull-ups: 4.7k external on SDA and SCL (fitted 2026-10-22). The Pico's weak
internal pull-ups are also enabled in firmware, harmlessly in parallel.

## Pico 2 pin assignments

| Signal | GPIO | Header pin | Connects to |
|---|---|---|---|
| A4988 **A** STEP | GP2 | 4 | driver A STEP |
| A4988 **A** DIR | GP3 | 5 | driver A DIR |
| A4988 **A** ENABLE (active low) | GP4 | 6 | driver A EN |
| A4988 **B** STEP | GP6 | 9 | driver B STEP |
| A4988 **B** DIR | GP7 | 10 | driver B DIR |
| A4988 **B** ENABLE (active low) | GP8 | 11 | driver B EN |
| A4988 MS1 | GP10 | 14 | MS1 on both drivers |
| A4988 MS2 | GP11 | 15 | MS2 on both drivers |
| A4988 MS3 | GP12 | 16 | MS3 on both drivers |
| A4988 RESET (active low) | GP13 | 17 | RST on both drivers |
| A4988 SLEEP (active low) | GP14 | 19 | SLP on both drivers |
| I2C0 SDA | GP16 | 21 | Pi GPIO12 |
| I2C0 SCL | GP17 | 22 | Pi GPIO13 |
| **LAC 1** position command (1 kHz PWM) | GP20 | 26 | LAC 1 X6 pin 5 |
| **LAC 2** position command (1 kHz PWM) | GP21 | 27 | LAC 2 X6 pin 5 |
| LAC power enable *(optional)* | GP22 | 29 | high-side switch on the LACs' supply |
| A4988 VDD | 3V3(OUT) | 36 | VDD on both drivers |
| Ground | GND | 3, 8, 13, 18, 23, 28, 33, 38 | drivers, LAC X6 pin 1, Pi |

Free: GP0/1 (UART0), GP5, GP9, GP15, GP18, GP19, GP26–28 (ADC-capable). Not on the header: GP23
(SMPS mode), GP24 (VBUS sense), GP25 (LED), GP29 (VSYS sense).

The LAC is a closed-loop controller: it reads the actuator's potentiometer
itself, so the Pico only commands a position. It reports nothing back. If
readback is ever wanted, tap each actuator's pot wiper (X2 pin 4, or X4 pin 2
for large actuators) into GP26/27 through 10k.

The LAC locks onto whichever input mode it sees first after power-up, so it
should be powered only once the firmware is outputting PWM. GP22 is there to
do that. The A4988 has no status outputs.

LAC tuning is on the board's own pots, read only at power-up, so power-cycle
it after changing them. If it hunts around the setpoint like an RC servo,
turn P3 (dead-band) counter-clockwise. P1 sets the maximum speed, and the two
P2 pots are the retract and extend limits, so a command beyond a limit parks
the actuator at that limit. Tie X6 pin 1 to the Pico's ground.

## Build, flash, log

You build locally. OpenOCD on the Pi bit-bangs SWD through the GPIO header
(no debug probe), and the defmt log comes back over RTT through an ssh tunnel.

```sh
rustup target add thumbv8m.main-none-eabihf   # rust-toolchain.toml also asks for it
cargo install defmt-print

cargo run --release        # build, flash, verify, reset, follow the log (Ctrl-C to stop)
scripts/flash.sh --no-log target/thumbv8m.main-none-eabihf/release/pg24-motion
```

`scripts/flash.sh` is the cargo runner. It copies the ELF and
`scripts/pg24-pico.cfg` to the Pi and runs OpenOCD there as `pi`, which is in
the `gpio` group, so no sudo is needed. Set `PG24_PI=user@host` to target
another Pi. OpenOCD's gdb port (3333) is open on the Pi while the runner
runs; forward it with `ssh -L 3333:localhost:3333` to debug.

## I2C protocol

The same framing as `MotorBus` / smbus2 block transfers:

- write `[reg, d0, d1, …]` stores `d…` at `reg, reg+1, …`; bytes landing on
  read-only registers are dropped
- a read returns bytes starting at the last `reg` written, padded with
  `0xff` past 0xff
- words are 16-bit little-endian

| reg | access | contents |
|---|---|---|
| 0x00 | r | STATUS: bit0 = LAC power on |
| 0x02 | r | ID: bytes `'P' 'G'` |
| 0x30 | rw | LAC_TARGET[2]: commanded position, 0–10000 = 0–100 % of stroke |
| 0x3e | rw | LAC_CTRL: bit0 = LAC power on (GP22) |
| 0x50 | rw | STEP_TARGET_SPEED[2]: i16 steps/s, wheels A and B |
| 0x54 | rw | STEP_ACCEL[2]: u16 steps/s² (default 800; 0 = don't move) |
| 0x58 | r | STEP_SPEED[2]: i16 steps/s, current |
| 0x60 | r | STEP_ODO[2]: i32 steps, wrapping |
| 0x70 | rw | STEP_CTRL: bit0/1 = enable A/B, bit2 = awake, bits 8–10 = microstep (0 full, 1 ½, 2 ¼, 3 ⅛, 4 1/16) |
| 0x72 | r | STEP_STATUS: bit0/1 = A/B ready, bit2/3 = A/B moving, bit4 = watchdog stopped the wheels |
| 0x74 | rw | STEP_ZERO: set bit0/1 to zero A/B's odometer; clears itself |
| 0x76 | rw | STEP_TIMEOUT_MS: watchdog, default 500 (0 = off) |
| 0x80–0xff | rw | scratch, for link testing |

**Wheels.** Each driver's STEP/DIR comes from a PIO0 state machine, which
takes one FIFO word per step (DIR plus the delay until the next step). The
firmware ramps each wheel toward its target speed at its ACCEL and keeps that
queue fed, planning at most 2 ms ahead, so a new speed takes effect within
about 2 ms plus the step underway. If the queue runs dry the motor stops with
STEP low, so a crashed or debugger-halted CPU can't leave a wheel turning.

- Both target speeds sit in one 4-byte block, so one write sets both wheels.
- **Watchdog:** if STEP_TARGET_SPEED isn't written for STEP_TIMEOUT_MS while a
  wheel is commanded to move, the firmware zeroes the targets and the wheels
  ramp to a stop. STEP_STATUS bit4 stays set until the next speed write. The
  host control loop must keep re-sending speeds.
- The odometer counts steps as they're queued (≤ 2 ms ahead of the wheel). It
  is open loop: steps lost to a stall or wheel slip aren't seen.
- Drivers boot disabled and asleep. A wheel moves only with its enable bit and
  awake set in STEP_CTRL, starting 1 ms after waking (A4988 charge-pump
  settle time). Changing the microstep mode changes the step size, so do it
  stopped and rescale speeds and odometry to match.

From the Pi (`i2ctransfer` is in `/usr/sbin`, which isn't on `pi`'s PATH):

```sh
tools/pi run python3 firmware/scripts/i2c_echo.py      # random scratch write/readback
tools/pi run python3 firmware/scripts/step_jog.py --motor 0 --speed 200 --seconds 2
tools/pi run python3 firmware/scripts/step_jog.py --microstep 4 --speed -3200 --accel 12800 --sleep
i2ctransfer -y 2 w5@0x42 0x30 0x88 0x13 0x88 0x13      # both LACs to 50 % (5000)
i2ctransfer -y 2 w3@0x42 0x3e 0x01 0x00                # LAC power on
i2ctransfer -y 2 w1@0x42 0x30 r4                       # LAC targets

i2ctransfer -y 2 w3@0x42 0x70 0x07 0x00                # enable A and B, wake, full step
i2ctransfer -y 2 w3@0x42 0x76 0x00 0x00                # watchdog off, for poking by hand
i2ctransfer -y 2 w5@0x42 0x50 0xc8 0x00 0x38 0xff      # A +200 steps/s, B -200
i2ctransfer -y 2 w1@0x42 0x50 r24                      # targets, accels, speeds, odometers
```

## Pi setup

See [`../docs/pi-setup.md`](../docs/pi-setup.md).
