# pg23-tof / control

Active-suspension control for a robot using an **ADTF3175 / ADSD3500** time-of-flight
camera. The goal: read the XYZ point cloud, map the ground ahead, and drive the
actively-controlled suspension from it: keep the chassis level over ramps under
either side, lift it over obstacles between the wheels, and duck it under
overhangs.

Runs on a Raspberry Pi 5 with the ADI ToF SDK built locally.

## Hardware access

- The dev kit is cabled **directly to the Pi's ethernet**: Pi `eth0`
  192.168.75.1, kit 192.168.75.2. On the Pi, `/etc/hosts` maps **`aditof`** to
  the kit's ethernet address, so use the SDK URI **`ip:aditof`**. It's also
  still on the office wifi (`192.168.2.235`, `aditof.localdomain`), but mode 2
  reaches ~39 fps over ethernet against ~30 over wifi.
  **Do not use `192.168.56.1`** — that is the ADI USB-ethernet-gadget default and
  is not how this kit is wired.
- The kit is powered over USB-C and needs a USB-PD source (it asks for 20 V;
  a bare 5 V bus with nothing on CC leaves it dead). It runs Ubuntu 20.04 with a
  **RAM overlay root**: changes to `/` vanish on reboot. For lasting changes,
  `sudo mount -o remount,rw /oldroot`, edit under `/oldroot`, remount `ro`.
  Changes made there are in `docs/pi-setup.md`.
- Login `analog` / `analog`, password only (no key installed):
  `SSHPASS=analog sshpass -e ssh analog@aditof` from the Pi. The kit also has a
  serial console over micro-B (`screen /dev/ttyUSB0 115200` when cabled).
- The Pi itself is **`pi@pg24-tof-pi`** (passwordless sudo). Code runs from
  **`~/control`**, a plain rsync'd copy (not a git checkout); `tools/pi
  sync|run|shell` pushes this working tree there (never deletes; skips `.git`,
  `.direnv/`, `out/`, `photos/`, `ground_calib.npz`, `lac_calib.npz`) and runs
  the command as `direnv exec . CMD`. Logged into the Pi, `cd ~/control` does
  the same: the bashrc direnv hook activates the venv
  (`~/control/.direnv/python-3.13.5`) and the SDK `PYTHONPATH`. The Pi's
  calibrations live in `~/control/ground_calib.npz` and `lac_calib.npz`.
  Changes made there are in `docs/pi-setup.md`.
- The **Pico 2** motion MCU is on the Pi's hat. SWD is bit-banged from the Pi:
  SWCLK=GPIO11, SWDIO=GPIO8 (OpenOCD's `raspberrypi5-gpiod.cfg` defaults).
  I2C: Pi `i2c-2` (GPIO12/13) ↔ Pico I2C0 (GPIO16 SDA / GPIO17 SCL), target
  address 0x42. See `firmware/README.md`.
- The camera is not always powered / reachable. `Status.Unreachable` (or
  "Server Connect Failed") out of `getCameraList` means check the kit, not the code.

## Environment

- `.envrc` (direnv) sets `PYTHONPATH=/home/pi/pg23-tof/ToF/build/bindings/python`.
  The binding is `aditofpython.cpython-313-aarch64-linux-gnu.so` — built against
  **CPython 3.13**, so the interpreter that imports it must match.
- Available: `numpy` 2.5, `matplotlib` 3.11. Backend is `qtagg`; on this box the
  display is X11-forwarded (`DISPLAY=localhost:10.0`), so GUI windows work but are
  not fast. **No `scipy`** — do plane fits / linear algebra with numpy directly.
- `aditofpython` reports API 6.1.0; ADSD3500 firmware 6.0.0.0.

## Data flow

```
Acq.cloud()  ->  LevelTracker.update()  ->  wheel_profiles()  ->  TerrainMap.observe(s)
  (sensor cloud)   (floor beside the car    |  (per-path bins)       (travel-frame map)
                    = true level, per frame) \-> ClearanceMap.observe(s)      |
                                                 (between-wheel clutter,     |
                                                  overhangs)                 |
       MotorBus.set_lac_percent() <- ScissorLeveler.update(terrain, s, v, roll, clearance)
```

## The car

Each side's front and rear legs are a geared scissor pair; **one LAC per side
sets that side's ride height** (extend = taller). Controllable: height and
roll; pitch is passive. Track 0.23 m; wheelbase 0.40 m at 0 % LAC, 0.335 m at
40 %, 0.21 m at 100 %; the legs use the full 0-100 %. Camera centred, ~0.10 m ahead of the
axle midpoint, ~17° down since the top was reseated (2026-10-30), and in line
with the direction of travel to within ~1° (`CarGeometry.camera_yaw_deg`, if
it ever isn't: `LevelTracker` turns its frames so X is along the travel). The
car doesn't hold its heading: it turned 1.6° reversing 0.2 m with both legs
equal (skid-steer on fixed rear wheels), and nothing corrects for that yet. Front (camera end) wheels are the driven ones
(stepper A right, B left); the rear wheels are fixed, so it skid-steers.
Which LAC channel is which side is found by `lac_sweep.py`. `tof_utils/scissor.py`
has the model. The four-actuator `control.Leveler` / `drive_forward.py`
predate this and don't match the car.

## Code in this directory

### `tof_utils/` — the reusable package

- **`sdk.py`** — the only code that imports `aditofpython`. `Camera` wrapper:
  `Camera("aditof", 2, 10)`, `grab()` → `(depth, ab, xyz)` copied out of SDK memory.
- **`acquire.py`** — acquisition runs in a **child process**
  (`python -m tof_utils.acquire`), never the parent: `requestFrame` holds the GIL
  and the SDK teardown is crash-prone (see Gotchas). Parent holds an `Acq`,
  calls `.cloud()` for each framed metric cloud. `acquire(cfg)` retries a child
  that dies on connect. The child redirects fd 1 → stderr because the SDK prints
  "Conn established" to stdout and would corrupt the frame stream.
- **`ground.py`** — `fit_plane` (RANSAC, numpy-only), `build_transform`, and
  `GroundFrame` (holds R/t + fit diagnostics; `.to_ground(pts)`, `.fit(cloud)`,
  `.save`/`.load` an npz).
- **`terrain.py`** — `RobotGeometry`, `wheel_profiles` (strip → per-X-bin median
  height), and **`TerrainMap`**: a travel-frame (odometry-indexed) continuous
  height estimate per wheel path, EMA-updated, queried by interpolation with
  contact-patch averaging and analytic `slope()`. `recenter()` slides its window.
  **`ClearanceMap`**: in the same travel frame, the top of floor clutter between
  the wheel paths and the underside of overhangs across the body's corridor
  (points split by height; cells only updated where seen, so an overhang that
  has left the top of the view stays mapped).
- **`scissor.py`** — DRAFT, the current controller. `CarGeometry` (measured
  dimensions), `LacMap` (LAC % ↔ leg height; placeholder until `lac_sweep.py`
  writes `lac_calib.npz`), `LevelTracker` (refits the floor beside the wheel
  paths each frame, so terrain heights and the chassis roll are against true
  level however the car tilts; the fit is trimmed, and refused if too little
  of it is on a plane, it covers too short a stretch, or it jumps, so mirror
  ghosts can't drag it off), `ScissorLeveler` (per-side leg heights from the
  ground under each side's wheels; ride height follows long ground changes;
  integral trim on measured roll; with a `ClearanceMap` the ride is raised or
  lowered so the body clears clutter and overhangs, clamping per side rather
  than shifting while clearance binds; `check_ahead` flags what can't be
  levelled or cleared), `BodyOdometry` (the front wheels are driven and the
  rear roll free, so changing height moves the body against the wheels by
  half the wheelbase change: lowering pulls it back; this turns wheel
  odometry into body travel, estimating the legs from the LAC commands), and
  `SimCar` for dry runs, which models the same effect and has a heading,
  so it can `spin` on the spot (turning `turn_eff` of what it's asked). The body dimensions in
  `CarGeometry` are measured from the lens (2026-10-30): belly 76 mm below,
  top 64 mm above, front 20 mm ahead, back 226 mm behind, 270 mm wide.
- **`control.py`** — `Leveler`: four-actuator policy (superseded). Rides a reference
  height/pitch low-passed over *distance travelled* (so short bumps become
  per-wheel residuals the actuators absorb, sustained grades tilt the chassis).
- **`hardware.py`** — I2C interface to the Pico motion MCU (`MotorBus`,
  `Drivetrain`, `Suspension`), in SI units over the firmware's register map.
  `bus=None` simulates odometry + actuators. `start()` before use,
  `Drivetrain.feed()` every loop (drive watchdog), `shutdown()` after.
  Defaults: 65 mm wheels, 200-step motors at 1/16 microstep; stepper A is the
  right wheel (`wheel_sides`), mounted mirrored (`invert`). Odometry is open
  loop; the LACs report nothing, so positions read back are the commands.
  `Drivetrain.drive_arc(metres, (vA, vB))` drives an arc (distance along the
  axle middle, ramps scaled so the ratio holds; a move too short to reach
  speed and brake again gets a lower peak); `drive_distance` straight or one
  wheel.
- **`seek.py`** — DRAFT. `find_target` (the nearest cluster of points above
  or hanging over the floor) and `aim`: parked, turn on the spot and look
  again until driving straight takes the target between the wheels or under
  one side's wheels. The camera closes the loop (the fixed rear wheels skid,
  so turns come out short), and each turn's result rescales the next.
  Turning only sets where the car meets an obstacle, not the angle it
  crosses at: a ramp has to lie roughly along the path. The maps are 1-D
  along a straight path, so steering is all done before the drive.
- **`steer.py`** — DRAFT. `Steerer`: while driving, the middle of the gap
  between whatever stands either side ahead (posts, walls: 6-20 cm high,
  outside the clutter band, within 0.5 m), steered for by pure pursuit,
  plus a `bias` learned while the passage is in view, which carries the
  car through the last ~0.6 m it can't see (the posts leave the view
  ~0.25 m ahead of the lens; the rear wheels are 0.3 m behind it).
  `Drivetrain.set_speeds({"left": .., "right": ..})` runs it.
- **`plotting.py`** — matplotlib rendering (import explicitly; keeps mpl off the
  control path). **`synth.py`** — synthetic clouds for tests / dry runs.

### Scripts

- **`ground_profile.py`** — CLI on the package. `--calibrate` writes
  `ground_calib.npz`; default run plots the wheel-path profiles; `--self-test`
  exercises the whole pipeline (geometry, TerrainMap, Leveler) on synthetic data,
  no camera.
- **`obstacle_drive.py`** — DRAFT loop on `scissor.py`: drive forward, keep the
  chassis level over smooth obstacles in the wheel paths, lift over clutter
  between them, duck under overhangs. Must start on flat floor (the first frame
  measures where the body sits). `--dry-run` simulates the car on scripted
  bumps and a plateau, `--clearance` on a one-sided ramp, a block and a bar (no
  camera or MCU). `--stop-too-tall` stops for what it can't level or clear.
  `--seek centre|left|right` first lines up on the nearest obstacle in view
  (`seek.py`), then drives just past it unless `--distance` is given.
  `--stall-check` (off by default, `StallGuard`): the
  stepper odometry only counts steps, so when the car is caught on a lip or
  slipping, the maps smear; every 6 cm of odometry the height profile ahead
  is matched against the last, and if it fits best unshifted, twice running,
  the car stops. With nothing standing in view it can't tell. `--dry-run
  --stuck M` sticks the simulated body at M.
  `--steer` keeps to the middle of a passage while driving (`steer.py`);
  `--dry-run --passage --nominal 0 --drift -8` is the roof on legs, with the
  car creeping 8 deg/m. `--nominal` sets the flat-floor ride height.
  Mirrors on the floor return nothing themselves and put ghosts below the
  floor: points more than `--max-dip` (4 cm) below it are dropped, as are
  wheel-path bins whose heights scatter, so mirrored ground is unseen and
  taken to be what it was. `--stop-blind` stops instead when the ground
  ahead or the floor beside the car can't be seen. `--dry-run --mirror`
  puts a mirror on the course.
- **`lac_sweep.py`** — parked on flat floor, steps the LACs and fits the floor
  at each step: writes `lac_calib.npz` (LAC % → leg height, which side LAC 1
  drives, roll lever).
- **`move.py`** / **`lac.py`** — drive a set distance (straight, one wheel with
  `--wheel left|right`, or an arc with `--radius` / `--speeds L R`); set or
  read LAC percent.
- **`drive_forward.py`** — older four-actuator draft loop (superseded).
- `firmware/` — Rust/Embassy firmware for the Pico 2 (RP2350A, target
  `thumbv8m.main-none-eabihf`). I2C register file at 0x42; drives two A4988
  wheel steppers and two Actuonix LAC boards (PWM position; tested on one). The
  register map is in `firmware/README.md`; `tof_utils/hardware.py` speaks it.
  `cargo run --release` builds locally, then `scripts/flash.sh` flashes it
  through OpenOCD on the Pi and streams defmt over RTT.
- `show_point_cloud.py` — live 3D point-cloud viewer (pyqtgraph/PyQt6), adapted
  from the deprecated Open3D example. `first_frame.py` — ADI's stock example.

## Git

- Work on `main`, push to `origin` (GitHub). The Pi has no checkout.
- Commit trailers: `Co-Authored-By: Claude Sonnet 5 <noreply@anthropic.com>`.

---

# ADI ToF SDK — Python API notes

Working notes for the `aditofpython` binding, aimed at headless data acquisition
and a control loop. Hardware is the ADTF3175 / ADSD3500 eval kit reached over the
network (see Hardware access above).

Facts are marked **[measured]** where they came from running against the camera and
**[source]** where they were read out of the SDK tree. Several **[source]** claims
are mode-dependent — confirm on hardware before relying on them.

## Importing the module

`.envrc` puts the build tree on `PYTHONPATH`. Outside direnv:

```python
import sys
sys.path.insert(0, "/home/pi/pg23-tof/ToF/build/bindings/python")
import aditofpython as tof
```

It is built against one specific CPython (3.13 here); the importing interpreter
must match.

## Minimal acquisition loop

```python
import numpy as np
import aditofpython as tof

system = tof.System()          # must outlive the camera — see Gotchas
cameras = []
system.getCameraList(cameras, "ip:aditof")          # "" for USB / on-target
camera = cameras[0]

camera.initialize()
modes = []
camera.getAvailableModes(modes)
camera.setMode(2)

camera.start()
frame = tof.Frame()
try:
    while True:
        if camera.requestFrame(frame) != tof.Status.Ok:
            break
        depth = np.asarray(frame.getData("depth")).copy()             # (H,W) uint16, mm
        xyz = np.asarray(frame.getData("xyz")).copy().view(np.int16)  # (H,W,3) int16, mm
        ...
finally:
    camera.stop()
```

Note `!= tof.Status.Ok`, not `if not status`. See Gotchas.

## What the data looks like

`frame.getData(name)` returns a buffer-protocol object, so `np.asarray()` wraps it
with no copy. Shape/dtype come from the plane's `FrameDataDetails`: 2D when
`subelementsPerElement == 1`, 3D otherwise.

| name | shape | buffer dtype | real dtype | units |
|---|---|---|---|---|
| `depth` | (H, W) | uint16 | uint16 | mm |
| `ab` | (H, W) | uint16 | uint16 | active brightness, 12-bit by default |
| `conf` | (H, W) | float32 | float32 | confidence |
| `xyz` | (H, W, 3) | uint16 | **int16** | mm |
| `metadata` | (128, 1) | uint8 | uint8 | header bytes |

**[source]** `camera_itof.cpp:420-450`. `raw` is explicitly skipped — unavailable.

Traps:

- `xyz` is signed but delivered through a `uint16` buffer (the binding picks its
  format from `subelementSize` alone; 2 bytes ⇒ `"H"`). You must `.view(np.int16)`
  or every negative coordinate wraps to a large positive one. **[measured]**
- `conf` is `float32` — 4 bytes, unlike the others. Don't assume a uniform 2-byte
  stride across planes.

**Sensor optical frame: X = right, Y = down, Z = forward (optical axis)**, in
millimetres. Divide by 1000 for metres. Confirmed on a live mode-2 frame: X mean
≈ 0, Y mean > 0 (floor below optical centre), Z all-positive. **[measured]**
X mean ≈ 0 doesn't fix X's sign, though: on the car, roll taken with +X as
right came out reversed (the right side up read as right side down,
2026-11-02). `build_transform` now takes the lateral axis from the floor
normal and the optical axis, the same way the map's left is built.
This matches the Y/Z sign flip `show_point_cloud.py` does for display.

**Which planes exist is per-mode**, from the mode's `frameContent`; `xyz` also
needs `camera.enableXYZframe(True)` (mode 2 has it on by default). Enumerate:

```python
details = tof.FrameDetails()
frame.getDetails(details)
for d in details.dataDetails:
    print(d.type, d.width, d.height, d.subelementSize, d.subelementsPerElement)
```

On **mode 2** the planes are **512×512**; `depth`, `ab`, `xyz` all present.
**[measured]**

`depth == 0` marks a pixel the depth-compute stage rejected. Roughly 80k–190k of
mode 2's 262,144 pixels are valid on an ordinary indoor scene (77k measured on one
close-range scene). Filter before doing statistics. **[measured]**

### Prefer `xyz` over reprojecting `depth`

The camera already produces metric XYZ — use it. If you do want to reproject,
`camera.getDetails(d)` gives `d.intrinsics`: `fx`, `fy`, `cx`, `cy`, Brown-Conrady
`k1`–`k6`, `p1`, `p2`, `codx`/`cody`.

Caveat: intrinsics read `fx=775.48 fy=775.59 cx=521.97 cy=530.36`, whose principal
point implies a 1024×1024 sensor while mode 2 delivers 512×512 — they likely need
halving for that mode. **Unverified.** **[measured, unresolved]**

### Metadata

Two ways: the `metadata` plane, and

```python
status, meta = frame.getMetadataStruct()
```

→ `Metadata` with `frameNumber`, `sensorTemperature`, `laserTemperature`,
`bitsInDepth`, `bitsInAb`, `bitsInConfidence`, `numberOfPhases`,
`numberOfFrequencies`, `xyzEnabled`, `elapsedTimeSecondsValue`, and more.

On modes where the mode's `headerSize` ini parameter is set, the header is also
written into the first 128 bytes of the `ab` plane, where it reads as a bright
streak in the first rows. Mode 2 does this. Zero it before treating `ab` as an
image: `ab.reshape(-1)[:128 // ab.itemsize] = 0`. **[measured]**

## API surface

From `bindings/python/aditofpython.cpp`. **[source]**

**`tof.System()`** — `getCameraList(list, uri)`. `uri` is `"ip:<addr>"` for
network, `""` for USB / on-target. Appends to the list you pass in.

**`tof.Camera`**:

- `initialize(configFilepath="")`, `start()`, `stop()`
- `setMode(n)`, `getAvailableModes(list)`
- `requestFrame(frame)` — blocks until a frame is ready
- `getDetails(cameraDetails)` — intrinsics, `minDepth`/`maxDepth`, `bitCount`,
  `serialNumber`, firmware versions
- `enableXYZframe(bool)`, `enableDepthCompute(bool)`
- `getAvailableControls(list)`, `setControl(name, value)`, `getControl(name, value)`
  — both string-valued
- `getFrameProcessParams()` → `(status, dict)`, `setFrameProcessParams(dict)`

Plus a large `adsd3500*` family talking to the imager directly. Likely relevant to
a control loop:

- `adsd3500SetFrameRate(n)` / `adsd3500GetFrameRate()` → `(status, fps)`
- `adsd3500SetConfidenceThreshold(n)` / `...Get...()`
- `adsd3500SetABinvalidationThreshold(n)` / `...Get...()`
- `adsd3500SetRadialThresholdMin(n)` / `...Max(n)` + getters — cheap in-sensor
  range gating, worth using before filtering in Python
- `adsd3500SetJBLFfilterEnableState(bool)`, `...FilterSize(n)` — bilateral filter
  on the depth map
- `adsd3500GetSensorTemperature()`, `adsd3500GetLaserTemperature()`

Getters return `(status, value)`; setters return a bare status.

**`tof.Frame`** — `getData(name)`, `getDataDetails(name, details)`,
`getDetails(details)`, `getMetadataStruct()`. Reuse one `Frame` across the loop;
`requestFrame` fills it in place.

**`tof.FrameHandler`** — `saveFrameToFile`, `readNextFrame(frame, path)` and
friends, for recording / replaying captures without hardware. Useful for testing a
control loop offline.

## Gotchas

**Every `Status` is truthy, including the failures.** `bool(tof.Status.Ok)`,
`bool(tof.Status.GenericError)` — all `True` (pybind11 enums define no `__bool__`).
`if not status:` never fires; `if status:` always passes. The error handling in
every ADI example under `bindings/python/examples/` is a silent no-op. Always
compare explicitly (`utils._ok()` does this). **[measured]**

**`requestFrame()` does not release the GIL.** A concurrent Python thread's
throughput fell ~444× (19,500 → 44 iters/sec) while acquisition ran. Acquisition
and control cannot be separate Python threads — the acquisition thread starves the
controller. Run both in one loop, or push acquisition into a subprocess and ship
results over a pipe. **[measured]**

**The network path buffers 10 frames** (`ZMQ_RCVHWM`, `network.h:58`). A loop
slower than the camera silently falls seconds behind — fatal for closed-loop
control. Drain to the newest frame each cycle; a queued frame returns in < 5 ms
while one still on the wire costs a full frame period, so the first slow grab is
the fresh one and draining is free. **[measured]**

```python
newest = None
while True:
    t = time.perf_counter()
    if camera.requestFrame(frame) != tof.Status.Ok:
        break
    newest = frame
    if time.perf_counter() - t > 0.005:
        break
```

**Slow the sensor rather than throttling your loop.**
`camera.adsd3500SetFrameRate(10)` reaches the chip (V4L2 `S_PARM` + host command
`0x22`), so less data crosses the link. Call it *after* `setMode()` — `setMode`
applies the mode's ini defaults, fps among them, and overwrites you. Throttling
your own loop instead piles surplus frames into the receive queue. **[measured]**

Over wifi, mode 2's native rate was link-limited: it reports 40 fps but frames
landed every ~33 ms. Over the direct gigabit ethernet it delivers ~39 fps.
**[measured]**

**`getData()` aliases SDK memory.** The array is a view into a buffer the SDK
reuses on the next `requestFrame`. `.copy()` anything you keep across iterations.

**Keep the `System` alive.** The camera holds a reference to `System`-owned state.
If `System` is collected while you hold the camera, undefined behaviour, not a
clean error.

**Exiting can abort.** The SDK's ZMQ context teardown races its receive thread
during C++ static destruction and intermittently aborts with "Context was
terminated" — *after* all Python work is done. Stop the camera, then `os._exit(rc)`,
and the process reports its real status. The OS reclaims the sockets. **[measured]**

## Related

- `/home/pi/pg23-tof/ToF/build/bindings/python/examples/point_cloud/` — a working
  viewer; its README covers acquisition-side details.
- `BUILD-LOCAL.md` (in the SDK tree) — building the SDK on this machine.
