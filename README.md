# PG24: ADTF3175 time-of-flight car

This folder contains the software to control this vehicle's actively-controlled
suspension from an ADI ToF camera.

- [`tof_utils/`](./tof_utils) — the reusable package: SDK wrapper, isolated
  acquisition, ground calibration, the rolling terrain map, and the suspension
  leveling policy.
- [`ground_profile.py`](./ground_profile.py) — calibrate against a flat surface,
  then plot the estimated ground profile under each wheel path.
  `--self-test` runs without a camera.
- [`obstacle_drive.py`](./obstacle_drive.py) — draft control loop: drive
  forward, keep the chassis level over ramps under either side, lift over
  obstacles between the wheels and duck under overhangs. `--seek` first
  turns the car to line up on the nearest obstacle, and `--steer` keeps it
  to the middle of a passage while it drives. `--dry-run` works
  with no camera or microcontroller. [`lac_sweep.py`](./lac_sweep.py)
  calibrates the leg linkage it relies on.
- [`move.py`](./move.py) — drive a set distance: straight, one wheel, or an
  arc (`--radius`, `--speeds`). [`lac.py`](./lac.py) sets or reads the
  actuator positions.
- [`firmware/`](./firmware) — Rust/Embassy firmware for the Pico 2 motion MCU.
  `cargo run --release` in there flashes it over SWD via the Pi and streams
  its log back.
- [`tools/pi`](./tools/pi) — develop here, run on the Pi: `tools/pi run
  python3 ground_profile.py` rsyncs this tree to `~/control` on the Pi and
  runs it there. To run things while logged into the Pi, `cd ~/control`
  (direnv activates the venv) and use `python3` as usual.
  [`docs/pi-setup.md`](./docs/pi-setup.md) lists what was configured on the Pi.

One fun thing I found out is that the dev kit exposes a serial port. If you want
to go change anything on the sensor itself, plug it into the Pi over a micro-B
cable and run `screen /dev/ttyUSB0 115200` after which you can log in
(`analog`:`analog`). I connected the dev kit to the office wifi via this method;
it should be accessible via SSH (e.g, `ssh analog@aditof`).
