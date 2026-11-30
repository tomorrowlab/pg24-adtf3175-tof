#!/usr/bin/env python3
"""Estimate the ground profile under each wheel path from the ToF point cloud.

Two steps:

  1. Calibrate.  Point the camera at a flat surface that fills most of the view:

         python ground_profile.py --calibrate

     Fits a plane and derives the sensor -> ground-frame transform (origin on
     the ground under the sensor, +X forward, +Y left, +Z up, surface at Z=0).
     Writes ground_calib.npz.

  2. Run.  With the camera in its working pose:

         python ground_profile.py                 # one-shot matplotlib window
         python ground_profile.py --live           # keep updating
         python ground_profile.py --save out.png   # headless

     Transforms the cloud, takes a strip along each wheel path (Y = +/-
     track/2), and reports the per-X-bin median height with a 15-85 band.

Geometry defaults are placeholders -- pass the real numbers (--track,
--camera-offset).  See the option groups in --help for the sampling knobs and
why an empty-looking plot usually means --frames / --x-bin / --strip.

No camera?  `python ground_profile.py --self-test` runs the geometry pipeline
on synthetic data.  The reusable pieces live in the `tof_utils` package.
"""

import argparse
import os
import sys
from pathlib import Path

import numpy as np

from tof_utils import (
    AcqConfig,
    GroundFrame,
    RobotGeometry,
    acquire,
    detect_x_span,
    wheel_profiles,
)
from tof_utils.ground import AXES, build_transform, fit_plane, transform
from tof_utils.synth import sensor_cloud

CALIB_PATH = Path(__file__).with_name("ground_calib.npz")


def _acq_config(args) -> AcqConfig:
    return AcqConfig(ip=args.ip, mode=args.mode, fps=args.fps,
                     frames=args.frames, max_range=args.max_range,
                     verbose=args.verbose)


def _geometry(args) -> RobotGeometry:
    return RobotGeometry(track=args.track, camera_offset=args.camera_offset,
                         strip=args.strip)


# --------------------------------------------------------------------------- #
# Commands                                                                    #
# --------------------------------------------------------------------------- #

def cmd_calibrate(args) -> int:
    print(f"capturing {args.calib_frames} frames of the flat surface ...")
    cfg = AcqConfig(ip=args.ip, mode=args.mode, fps=args.fps,
                    frames=args.calib_frames, max_range=args.max_range,
                    verbose=args.verbose)
    pts, acq = acquire(cfg, "calibration capture")
    acq.close()
    print(f"  {len(pts):,} valid points")

    ground = GroundFrame.fit(pts, forward_axis=args.forward_axis,
                             thresh=args.plane_thresh, iters=args.ransac_iters,
                             extra_meta={"ip": args.ip, "mode": args.mode})
    ground.save(CALIB_PATH)

    m = ground.meta
    print(f"\nwrote {CALIB_PATH.name}")
    print(f"  sensor height   : {m['height_m'] * 1000:8.1f} mm")
    print(f"  pitch (down +)  : {m['pitch_deg']:8.2f} deg")
    print(f"  roll            : {m['roll_deg']:8.2f} deg")
    print(f"  plane fit rms   : {m['rms_mm']:8.2f} mm   "
          f"({m['inlier_frac'] * 100:.0f}% inliers)")
    if m["rms_mm"] > 15.0:
        print("  ! high rms -- surface may not be flat or the view is too oblique")
    if m["inlier_frac"] < 0.5:
        print("  ! <50% inliers -- aim the camera so the flat surface fills the view")
    return 0


def _profiles(cloud_sensor, ground, geom, args):
    g = ground.to_ground(cloud_sensor)
    return wheel_profiles(g, geom, x_min=args.x_min, x_max=args.x_max,
                          x_bin=args.x_bin, min_pts=args.min_pts,
                          z_clip=args.z_clip)


def cmd_run(args) -> int:
    try:
        ground = GroundFrame.load(CALIB_PATH)
    except FileNotFoundError as exc:
        print(f"{exc} -- run:  python {Path(__file__).name} --calibrate",
              file=sys.stderr)
        return 1
    geom = _geometry(args)

    headless = args.save and not os.environ.get("DISPLAY")
    if not args.save and not os.environ.get("DISPLAY") and not os.environ.get("MPLBACKEND"):
        print("warning: no DISPLAY; use --save out.png or set MPLBACKEND=Agg",
              file=sys.stderr)

    import matplotlib
    if headless:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from tof_utils.plotting import draw_profiles

    fig, axes = plt.subplots(2, 1, sharex=True, sharey=True, figsize=(9.0, 7.5))
    fig.subplots_adjust(top=0.90, hspace=0.30)

    first, acq = acquire(_acq_config(args), "capture")

    lo, hi = detect_x_span(ground.to_ground(first), geom, args.z_clip)
    print(f"ground returns span X = {lo:.2f}..{hi:.2f} m ahead of the sensor")
    if args.x_min is None:
        args.x_min = lo
    if args.x_max is None:
        args.x_max = hi

    def render(cloud, info=""):
        profs = _profiles(cloud, ground, geom, args)
        draw_profiles(axes, [profs["left"], profs["right"]], ground,
                      x_range=(args.x_min, args.x_max), z_clip=args.z_clip,
                      frame_info=info)
        return profs

    try:
        if args.live:
            plt.ion()
            fig.show()
            i, cloud = 0, first
            while plt.fignum_exists(fig.number):
                i += 1
                render(cloud, f"update {i}")
                fig.canvas.draw_idle()
                plt.pause(max(0.05, args.interval))
                cloud = acq.cloud()
            return 0
        profs = render(first)
    except KeyboardInterrupt:
        return 0
    finally:
        acq.close()

    for side in ("left", "right"):
        p = profs[side]
        print(f"{side:5s}: {p['n']:,} strip pts   grade {p['grade_deg']:+.1f} deg   "
              f"roughness {p['rough_m'] * 1000:.0f} mm rms")
    if args.save:
        fig.savefig(args.save, dpi=110)
        print(f"wrote {args.save}")
    else:
        plt.show()
    return 0


# --------------------------------------------------------------------------- #
# Self-test (no camera)                                                       #
# --------------------------------------------------------------------------- #

def run_self_test(args) -> int:
    rng = np.random.default_rng(42)
    H, pitch, roll = 0.42, np.radians(22.0), np.radians(3.0)
    geom = RobotGeometry(track=0.50, camera_offset=0.0, strip=0.10)

    flat = sensor_cloud(lambda x, y: np.zeros_like(x), height=H, pitch=pitch,
                        roll=roll, rng=rng)
    normal, offset, info = fit_plane(flat, args.plane_thresh, args.ransac_iters, rng)
    R, t, diag = build_transform(normal, offset, "z")
    ground = GroundFrame(R=R, t=t, meta={**diag, **info})  # no "created" -> age "unknown"

    flat_rms_mm = float(np.sqrt(np.mean(transform(flat, R, t)[:, 2] ** 2)) * 1000.0)

    def bumpy(x, y):
        ridge = 0.040 * np.exp(-0.5 * ((x - 1.2) / 0.10) ** 2) * (np.abs(y - 0.25) < 0.15)
        dip = -0.030 * np.exp(-0.5 * ((x - 1.6) / 0.10) ** 2) * (np.abs(y + 0.25) < 0.15)
        return ridge + dip

    scene = sensor_cloud(bumpy, height=H, pitch=pitch, roll=roll, rng=rng)
    x_min = args.x_min if args.x_min is not None else 0.15
    x_max = args.x_max if args.x_max is not None else 2.60
    profs = wheel_profiles(transform(scene, R, t), geom, x_min=x_min, x_max=x_max)
    left, right = profs["left"], profs["right"]

    def peak(prof, lo, hi):
        m = (prof["xc"] >= lo) & (prof["xc"] <= hi) & np.isfinite(prof["z_med"])
        return prof["z_med"][m]

    ridge_mm = float(np.nanmax(peak(left, 1.0, 1.4)) * 1000.0)
    dip_mm = float(np.nanmin(peak(right, 1.4, 1.8)) * 1000.0)

    checks = [
        ("sensor height", diag["height_m"] * 1000, 420.0, 8.0, "mm"),
        ("pitch", diag["pitch_deg"], 22.0, 1.0, "deg"),
        ("roll", diag["roll_deg"], 3.0, 1.0, "deg"),
        ("flat-surface Z rms", flat_rms_mm, 0.0, 6.0, "mm"),
        ("left ridge height", ridge_mm, 40.0, 12.0, "mm"),
        ("right dip depth", dip_mm, -30.0, 12.0, "mm"),
    ]
    print(f"plane fit: {info['rms_mm']:.2f} mm rms, "
          f"{info['inlier_frac'] * 100:.0f}% inliers\n")
    ok_all = True
    for name, got, want, tol, unit in checks:
        ok = abs(got - want) <= tol
        ok_all &= ok
        print(f"  [{'ok' if ok else 'FAIL'}] {name:22s} {got:+8.1f} {unit}"
              f"   (want {want:+.0f} +/- {tol:g})")

    # exercise the rolling map too
    _selftest_terrain(geom)

    if args.save:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        from tof_utils.plotting import draw_profiles
        fig, axes = plt.subplots(2, 1, sharex=True, sharey=True, figsize=(9.0, 7.5))
        fig.subplots_adjust(top=0.90, hspace=0.30)
        draw_profiles(axes, [left, right], ground, x_range=(x_min, x_max),
                      z_clip=args.z_clip, frame_info="self-test (synthetic)")
        fig.savefig(args.save, dpi=110)
        print(f"\nwrote {args.save}")

    print("\nself-test:", "PASS" if ok_all else "FAIL")
    return 0 if ok_all else 1


def _selftest_terrain(geom) -> None:
    """Roll the robot forward over a synthetic ramp, feeding ground-frame
    clouds into the map, then check the height and slope it reports for a
    point that has already scrolled behind the sensor."""
    from tof_utils import TerrainMap

    rng = np.random.default_rng(1)
    # travel-frame height: flat, ramp 0.6->1.4 m rising 50 mm, flat.  Slope 0.0625.
    ramp = lambda p: np.clip((p - 0.6) / 0.8, 0.0, 1.0) * 0.05

    tmap = TerrainMap(geom, cell=0.02)
    for step in range(20):
        s = step * 0.05
        x = rng.uniform(0.10, 1.00, 25000)             # ground-frame X, ahead
        y = rng.uniform(-0.35, 0.35, 25000)            # spans both wheel strips
        z = ramp(s + geom.sensor_ahead + x) + rng.normal(0.0, 0.003, x.size)
        cloud_g = np.column_stack([x, y, z]).astype(np.float32)
        tmap.observe(s, wheel_profiles(cloud_g, geom, x_min=0.1, x_max=0.95))
        tmap.recenter(s)

    q = 1.2                                            # travel coord, on the ramp
    got = tmap.height("left", q)
    want = float(ramp(np.array([q]))[0])
    slope = tmap.slope("left", q)
    tag = "ok" if abs(got - want) < 0.008 and abs(slope - 0.0625) < 0.02 else "FAIL"
    print(f"  [{tag}] terrain map          z={got * 1000:+.0f} mm slope={slope:+.3f}"
          f"   (want z={want * 1000:+.0f} mm slope=+0.063)")

    # leveling policy: drive a 40 mm hump under the front wheels and check the
    # front actuator target tracks it up and back to ~0 -- continuously.
    from tof_utils.control import Leveler
    hump = lambda p: 0.040 * np.exp(-0.5 * ((p - 1.5) / 0.12) ** 2)
    bump = TerrainMap(geom, cell=0.02)
    lev = Leveler(geom)
    front_targets = []
    for step in range(60):
        s = step * 0.03                               # 1.8 m of travel
        x = np.random.default_rng(step).uniform(0.10, 1.00, 20000)
        y = np.random.default_rng(step + 99).uniform(-0.35, 0.35, 20000)
        z = hump(s + geom.sensor_ahead + x)
        bump.observe(s, wheel_profiles(
            np.column_stack([x, y, z]).astype(np.float32), geom,
            x_min=0.10, x_max=0.95))
        bump.recenter(s)
        tgt, _ = lev.update(bump, s, 0.05)
        front_targets.append(tgt[("front", "left")] or 0.0)
    peak = max(front_targets)
    settled = front_targets[-1]
    jumps = max(abs(a - b) for a, b in zip(front_targets, front_targets[1:]))
    tag = ("ok" if peak > 0.025 and abs(settled) < 0.010 and jumps < 0.012
           else "FAIL")
    print(f"  [{tag}] leveling policy      peak {peak * 1000:+.0f} mm, "
          f"settled {settled * 1000:+.0f} mm, max step {jumps * 1000:.0f} mm"
          f"   (want peak > +25, settled ~ 0, step < 12)")


# --------------------------------------------------------------------------- #

def _add_args(ap):
    cam = ap.add_argument_group("camera / acquisition")
    cam.add_argument("--ip", default="aditof",
                     help="camera IP or host for the SDK's ip: URI (default: aditof)")
    cam.add_argument("--mode", type=int, default=2,
                     help="sensor mode; 2 is 512x512 with depth+ab+xyz (default: 2)")
    cam.add_argument("--fps", type=int, default=10,
                     help="sensor capture rate; lower cuts link bandwidth (default: 10)")
    cam.add_argument("--frames", type=int, default=5,
                     help="frames merged into one cloud per profile. More = denser "
                          "and less noisy, but the ground must be static across them "
                          "(default: 5)")
    cam.add_argument("--calib-frames", type=int, default=12,
                     help="frames merged for the --calibrate plane fit (default: 12)")
    cam.add_argument("--max-range", type=float, default=4.0,
                     help="discard returns farther than this many metres, before "
                          "any transform (default: 4)")

    geo = ap.add_argument_group("robot geometry (PLACEHOLDER defaults -- set these)")
    geo.add_argument("--track", type=float, default=0.10,
                     help="centre-to-centre distance between the two wheel paths, m. "
                          "Paths sit at Y = +/- track/2 in the ground frame "
                          "(default: 0.10)")
    geo.add_argument("--camera-offset", type=float, default=0.0,
                     help="lateral offset of the sensor from the robot centreline, "
                          "+ve = sensor is left of centre, m (default: 0)")
    geo.add_argument("--strip", type=float, default=0.10,
                     help="full width of the Y band sampled around each wheel path, "
                          "m. Roughly the tyre width (default: 0.10)")

    prof = ap.add_argument_group("profile sampling")
    prof.add_argument("--x-min", type=float, default=None,
                      help="near edge of the plotted range, m (default: auto)")
    prof.add_argument("--x-max", type=float, default=None,
                      help="far edge of the plotted range, m (default: auto -- just "
                           "past the farthest bin with ground data)")
    prof.add_argument("--x-bin", type=float, default=0.05,
                      help="longitudinal bin width, m (default: 0.05)")
    prof.add_argument("--min-pts", type=int, default=6,
                      help="a bin with fewer points than this reports no height "
                           "(default: 6)")
    prof.add_argument("--z-clip", type=float, default=0.25,
                      help="drop points more than this far above/below the "
                           "calibrated ground before binning, m. Removes walls and "
                           "the near-field reflection blob; also caps a tall "
                           "obstacle's apparent height (default: 0.25)")

    fit = ap.add_argument_group("plane fit (--calibrate only)")
    fit.add_argument("--forward-axis", default="z", choices=list(AXES),
                     help="which sensor axis points forward (default: z, the "
                          "optical axis)")
    fit.add_argument("--plane-thresh", type=float, default=0.012,
                     help="RANSAC inlier distance to the flat surface, m (default: 0.012)")
    fit.add_argument("--ransac-iters", type=int, default=300,
                     help="RANSAC iterations for the plane fit (default: 300)")

    out = ap.add_argument_group("output")
    out.add_argument("--live", action="store_true",
                     help="keep capturing and redrawing until the window is closed")
    out.add_argument("--interval", type=float, default=0.1,
                     help="minimum seconds between --live redraws (default: 0.1)")
    out.add_argument("--save", metavar="PATH",
                     help="write the plot to PATH instead of opening a window")


def main() -> int:
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--calibrate", action="store_true",
                    help="fit the transform against a flat surface and exit")
    ap.add_argument("--self-test", action="store_true",
                    help="run the geometry pipeline on synthetic data (no camera)")
    ap.add_argument("--verbose", action="store_true",
                    help="show the acquisition subprocess's SDK chatter on stderr")
    _add_args(ap)
    args = ap.parse_args()

    if args.self_test:
        return run_self_test(args)
    if args.calibrate:
        return cmd_calibrate(args)
    return cmd_run(args)


if __name__ == "__main__":
    try:
        rc = main()
    except RuntimeError as exc:
        print(f"error: {exc}", file=sys.stderr)
        rc = 1
    # os._exit rather than a normal return: skips a Qt event-loop shutdown that
    # can hang after the window closes.  The parent never loads the SDK.
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(rc)
