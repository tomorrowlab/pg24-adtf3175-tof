#!/usr/bin/env python3
"""DRAFT: drive forward, keeping the chassis level over ramps under either
side, lifting it over obstacles between the wheels and ducking it under
overhangs.

Each frame:

    cloud  ->  LevelTracker (floor beside the car = true level)  ->  wheel-path
    profiles in that frame  ->  TerrainMap (travel frame)  ->  ScissorLeveler
    (ground under each side's wheels, after the lookahead)  ->  LAC per side
                 ClearanceMap (floor clutter between the wheels, overhangs)
                 raises or lowers the ride to clear them

Ramps under the wheels are smooth; the floor more than ~5 cm outside the
tyres must stay flat and in view.

Dry run, no camera or MCU -- a simulated car on scripted obstacles, faster
than real time:

    python3 obstacle_drive.py --dry-run
    python3 obstacle_drive.py --dry-run --model-error 1.2   # linkage off by 20 %
    python3 obstacle_drive.py --dry-run --tall --stop-too-tall   # stops
    python3 obstacle_drive.py --dry-run --clearance   # ramp, then over, then under

--stop-too-tall (off by default) stops for ground ahead whose left/right
difference the legs can't level, or that the body can't get over or under.

A mirror on the floor returns almost nothing itself, and what it bounces
the light onto reads as ghosts below the floor.  Points more than
--max-dip below the floor are dropped, so ground under a mirror is unseen
and taken to be what it was; --stop-blind stops instead when the wheel
paths ahead, or the floor beside the car, can't be seen.

    python3 obstacle_drive.py --dry-run --clearance --mirror
    python3 obstacle_drive.py --dry-run --clearance --mirror --max-dip 0.15   # unfiltered

--stall-check stops the car when the wheels turn 6 cm but what stands ahead
doesn't come closer, twice running (caught on a lip, or slipping).

    python3 obstacle_drive.py --dry-run --clearance --stuck 1.5 --stall-check

--seek centre|left|right first lines the car up, parked, on the nearest
obstacle in view (tof_utils.seek): turn on the spot, look again, until
driving straight takes it between the wheels (centre: a block to go over, a
bar to go under) or under that side's wheels (a ramp to level over).  Then
it drives straight past it, unless --distance says otherwise.

    python3 obstacle_drive.py --dry-run --seek centre   # a block off to the left
    python3 obstacle_drive.py --dry-run --seek left     # a ramp off to the right

--steer steers for the middle of a passage while driving: posts or walls
either side, 6-20 cm high, nearer than 0.5 m each side (tof_utils.steer).
With --seek it otherwise keeps steering the target onto its aim while it's
still more than 0.35 m ahead.  With neither in view it drives as straight
as the wheels go.

    python3 obstacle_drive.py --dry-run --passage --nominal 0 --drift -8          # hits a leg
    python3 obstacle_drive.py --dry-run --passage --nominal 0 --drift -8 --steer  # doesn't

On the car (after lac_sweep.py has written lac_calib.npz, and with a fresh
ground_calib.npz), starting on flat floor -- the first frame measures where
the body sits:

    tools/pi run python3 obstacle_drive.py --distance 1.5
    tools/pi run python3 obstacle_drive.py --seek centre --stop-too-tall
"""

from __future__ import annotations

import argparse
import dataclasses
import math
import signal
import time

import numpy as np

from tof_utils import SIDES, ClearanceMap, GroundFrame, TerrainMap, wheel_profiles
from tof_utils.scissor import (
    BodyOdometry, CarGeometry, LacMap, LevelParams, LevelTracker, ScissorLeveler, SimCar,
)
from tof_utils.seek import AIMS, aim, aim_offset, find_target, target_line
from tof_utils.steer import Steerer

CALIB_PATH = "ground_calib.npz"
LAC_CALIB_PATH = "lac_calib.npz"


def demo_world(p, y, *, geom: CarGeometry = CarGeometry()):
    """Flat floor with smooth obstacles in the wheel paths, 8 cm wide:
    a 25 mm bump under the left wheels at 0.9 m, a 30 mm ramp-and-plateau
    under both from 1.6 m, a 20 mm bump under the right wheels at 3.0 m."""
    p, y = np.asarray(p, float), np.asarray(y, float)
    on_l = np.abs(y - geom.track / 2) < 0.04
    on_r = np.abs(y + geom.track / 2) < 0.04

    def bump(c, h, length):
        u = np.clip((p - c) / length, -0.5, 0.5)
        return h * 0.5 * (1 + np.cos(2 * np.pi * u))

    plateau = 0.030 * np.clip((p - 1.6) / 0.4, 0, 1) * np.clip((2.4 - p) / 0.4 + 1, 0, 1)
    z = np.zeros(np.broadcast(p, y).shape)
    z += np.where(on_l, bump(0.9, 0.025, 0.35), 0.0)
    z += np.where(on_l | on_r, plateau, 0.0)
    z += np.where(on_r, bump(3.0, 0.020, 0.30), 0.0)
    return z


def tall_world(p, y, *, geom: CarGeometry = CarGeometry()):
    """A 70 mm ramp-and-plateau under the left wheels only, from 1.0 m: more
    side-to-side difference than the legs can level.  The car should stop."""
    p, y = np.asarray(p, float), np.asarray(y, float)
    on_l = np.abs(y - geom.track / 2) < 0.04
    return np.where(on_l, 0.070 * np.clip((p - 1.0) / 0.5, 0, 1), 0.0)


def clearance_world(p, y, *, geom: CarGeometry = CarGeometry()):
    """A 25 mm ramp-and-plateau under the left wheels only from 0.5 m, then
    a 190 mm block between the wheel paths at 1.7 m.  Pair with
    :data:`CLEARANCE_OVERHEAD`, a bar to duck under."""
    p, y = np.asarray(p, float), np.asarray(y, float)
    on_l = np.abs(y - geom.track / 2) < 0.04
    ramp = 0.025 * np.clip((p - 0.5) / 0.25, 0, 1) * np.clip((1.2 - p) / 0.25, 0, 1)
    block = (np.abs(y) < 0.05) & (p > 1.7) & (p < 1.85)
    return np.where(on_l, ramp, 0.0) + np.where(block, 0.190, 0.0)


CLEARANCE_OVERHEAD = ((2.7, 2.85, 0.32, 0.37),)   # a bar 320 mm up at 2.7 m
MIRROR = ((1.4, 3.2, -0.7, 0.7),)   # under and beside the path from 1.4 m


# The roof on legs from 2026-10-30, for --passage: legs 40 mm square whose
# inner faces are 149 mm right and 160 mm left of the start line, front pair
# 0.55 m and back pair 0.85 m ahead of the axle midpoint (the lens 0.45 /
# 0.75 m from them), and the roof 268 mm up.
PASSAGE_POSTS = tuple((x0, x0 + 0.04, y0, y0 + 0.04, 0.268)
                      for x0 in (0.55, 0.85) for y0 in (-0.189, 0.160))
PASSAGE_OVERHEAD = ((0.55, 0.89, 0.268, 0.29, -0.19, 0.20),)


def passage_world(p, y):
    p, y = np.asarray(p, float), np.asarray(y, float)
    z = np.zeros(np.broadcast(p, y).shape)
    for x0, x1, y0, y1, zt in PASSAGE_POSTS:
        z = np.where((p > x0) & (p < x1) & (y > y0) & (y < y1), zt, z)
    return z


def seek_world(aim_at):
    """For --seek, on flat floor: a 190 mm block 10 cm wide, 1.3 m ahead and
    30 cm left (``centre``), or a 30 mm ramp-and-plateau 15 cm wide and 0.8 m
    long, its middle 1.4 m ahead and 25 cm right, pointing back at the car's
    start (``left`` / ``right``).  ``.target`` is its middle.

    Turning on the spot only sets where the car meets an obstacle, not the
    angle it crosses at, so a ramp has to lie roughly along the path."""
    if aim_at == "centre":
        def f(x, y):
            x, y = np.asarray(x, float), np.asarray(y, float)
            return np.where((np.abs(x - 1.36) < 0.06) & (np.abs(y - 0.30) < 0.05), 0.190, 0.0)
        f.target = (1.36, 0.30)
    else:
        c, s = 1.4 / math.hypot(1.4, 0.25), -0.25 / math.hypot(1.4, 0.25)

        def f(x, y):
            x, y = np.asarray(x, float), np.asarray(y, float)
            u, v = c * x + s * y - math.hypot(1.4, 0.25), -s * x + c * y
            ramp = 0.030 * np.clip((u + 0.4) / 0.25, 0, 1) * np.clip((0.4 - u) / 0.25, 0, 1)
            return np.where(np.abs(v) < 0.075, ramp, 0.0)
        f.target = (1.4, -0.25)
    return f


def seek_target(geom, pct, look, spin, args):
    """Line the car up on the nearest obstacle (see tof_utils.seek); returns
    how far to drive to take the body past it, or None if there's nothing to
    aim at.  The turn is reckoned about the axle midpoint; the camera
    corrects whatever the car really does.  With --steer there's no turn:
    one look for the distance, and the steering takes it from there."""
    if args.steer:
        target = look()
        if target is None:
            print("aim: nothing in view to aim at")
            return None
        print(f"aim: target {target.x_near:.2f}-{target.x_far:.2f} m ahead, "
              f"{target.y * 1000:+.0f} mm left, {target.width * 1000:.0f} mm wide, "
              f"{target.height * 1000:.0f} mm tall; steering for it")
        return geom.sensor_ahead + target.x_far + geom.body_rear + 0.10
    y_aim = aim_offset(args.seek, geom.track)
    target, lined_up = aim(look, spin, y_aim, pivot_x=-geom.sensor_ahead,
                           tol=args.aim_tol, max_turns=args.max_turns)
    if target is None or not lined_up:
        return None
    return geom.sensor_ahead + target.x_far + geom.body_rear + 0.10


def look_for(cloud_fn, args, tracker, rng=None):
    """A look() for tof_utils.seek.aim: fit the whole floor in view (it reaches
    further than the level reference beside the car) and find the target.
    If that fit disagrees with the floor beside the car -- it can lock onto
    the ghost of a ceiling in a mirror -- use the floor beside the car."""
    def look():
        cloud = cloud_fn()
        floor = GroundFrame.fit(cloud, rng=rng).yawed(tracker.geom.camera_yaw_deg)
        near = tracker.update(cloud)
        if tracker.ok and (abs(floor.height - near.height) > 0.02
                           or abs(floor.pitch_deg - near.pitch_deg) > 2.0
                           or abs(floor.roll_deg - near.roll_deg) > 2.0):
            print(f"aim: floor fit {floor.height * 1000:.0f} mm / {floor.pitch_deg:.1f} deg "
                  f"disagrees with the floor beside the car ({near.height * 1000:.0f} mm / "
                  f"{near.pitch_deg:.1f} deg); using that")
            floor = near
        g = floor.to_ground(cloud)
        return find_target(g, x_range=(0.25, args.seek_range),
                           min_height=args.seek_min_height)
    return look


class TooTallGuard:
    """Stop for ground the car can't get through, once
    :meth:`ScissorLeveler.check_ahead` has flagged it within ``within`` m of
    the body in ``frames`` updates in a row.  Not sooner: one noisy frame
    isn't enough, and an obstacle seen from afar (or from the wrong height --
    a roof edge-on) can look worse than it is; the leveler starts adjusting
    for it ``clear_lead_m`` out and the camera gets a better look meanwhile."""

    def __init__(self, leveler, frames=2, within=0.3):
        self.leveler, self.frames, self.within, self._n = leveler, frames, within, 0

    def __call__(self, terrain, s, clearance=None):
        hit = self.leveler.check_ahead(terrain, s, clearance=clearance)
        hit = hit if hit and hit[0] - s <= self.within else None
        self._n = self._n + 1 if hit else 0
        if self._n >= self.frames:
            q, reason = hit
            return f"stopping at {q:.2f} m ({q - s:.2f} m ahead): {reason}"
        return None


class BlindGuard:
    """Stop when the camera can't see the ground: the wheel paths just ahead
    have had no estimate for ``frames`` updates in a row (a mirror, a hole
    deeper than --max-dip, a floor too dark to return), or the floor beside
    the car hasn't been seen for ``ref_frames``."""

    def __init__(self, geom, frames=5, ref_frames=20, span=(0.25, 0.6), min_cover=0.3):
        self.geom, self.frames, self.ref_frames = geom, frames, ref_frames
        self.span, self.min_cover = span, min_cover
        self._n = self._r = 0

    def __call__(self, terrain, tracker, s):
        lo, hi = (s + self.geom.sensor_ahead + d for d in self.span)
        blind = [side for side in SIDES if terrain.coverage(side, lo, hi) < self.min_cover]
        self._n = self._n + 1 if blind else 0
        self._r = 0 if tracker.ok else self._r + 1
        if self._n >= self.frames:
            return (f"stopping: can't see the ground {lo - s:.2f}-{hi - s:.2f} m ahead "
                    f"under the {' and '.join(blind)} wheels")
        if self._r >= self.ref_frames:
            return "stopping: can't see the floor beside the car to level against"
        return None


class StallGuard:
    """Stop when the wheels turn but the car doesn't move: caught on a lip,
    slipping.  The stepper odometry only counts steps, so it can't tell, and
    the maps (indexed by it) smear what's ahead along the path.

    Every ``window`` m of odometry, the height profile ahead (per ``cell``-m
    bin of distance, within 0.5 m either side, ``x_range`` ahead: the
    95th-percentile height of what stands over 10 mm, or 0 where only floor
    shows) is matched against the last check's.  Moving
    ``window``, it should have come that much closer.  If it matches clearly
    better near no shift at all -- mean height difference smaller by
    ``min_gain`` m and a third -- ``frames`` checks in a row, it's stuck.
    Heights rather than presence, so a ramp or a long plateau, not just an
    edge, gives it away.  On a profile flatter than ``min_relief`` it can't
    tell, and says nothing."""

    def __init__(self, window=0.06, frames=2, x_range=(0.3, 1.5), cell=0.01,
                 min_relief=0.015, min_gain=0.002):
        self.window, self.frames, self.x_range, self.cell = window, frames, x_range, cell
        self.min_relief, self.min_gain = min_relief, min_gain
        self._ref, self._n = None, 0

    def _profile(self, g):
        lo, hi = self.x_range
        p = g[(np.abs(g[:, 1]) < 0.5) & (g[:, 0] > lo) & (g[:, 0] < hi)]
        nb = int(round((hi - lo) / self.cell))
        idx = ((p[:, 0] - lo) / self.cell).astype(int)
        h = np.full(nb, np.nan)
        order = np.argsort(idx)
        idx, z = idx[order], p[order, 2]
        cells, start, count = np.unique(idx, return_index=True, return_counts=True)
        for c, i0, n in zip(cells, start, count):
            if n >= 5 and c < nb:
                up = z[i0:i0 + n][z[i0:i0 + n] > 0.01]
                h[c] = np.percentile(up, 95) if len(up) >= 5 else 0.0
        return h

    def _error(self, ref, now, k):
        """Mean height difference with things ``k`` bins closer now, over the
        bins where something stands in either (bare floor matches at any
        shift and would only dilute it)."""
        a, b = (ref[k:], now[:len(now) - k]) if k >= 0 else (ref[:k], now[-k:])
        ok = np.isfinite(a) & np.isfinite(b) & ((a > 0) | (b > 0))
        return float(np.mean(np.abs(a[ok] - b[ok]))) if ok.sum() >= 10 else math.inf

    def __call__(self, g, s):
        now = self._profile(g)
        if self._ref is None:
            self._ref = (s, now)
            return None
        s0, ref = self._ref
        ds = s - s0
        if ds < self.window:
            return None
        self._ref = (s, now)
        if not (np.nanmax(now) - np.nanmin(now) >= self.min_relief if np.isfinite(now).any()
                else False):
            self._n = 0
            return None
        k = int(round(ds / self.cell))
        still = min(self._error(ref, now, j) for j in range(-2, 2))
        moved = min(self._error(ref, now, j) for j in range(k - 2, k + 3))
        stuck = math.isfinite(still) and moved - still >= max(self.min_gain, moved / 3)
        self._n = self._n + 1 if stuck else 0
        if self._n >= self.frames:
            return (f"stopping: the wheels turned {ds * 1000:.0f} mm but what's ahead didn't come "
                    "closer: stuck or slipping")
        return None


def make_clearance(geom, leveler):
    return ClearanceMap(sensor_ahead=geom.sensor_ahead, centre_half=geom.centre_half_y,
                        corridor_half=geom.body_width / 2,
                        split=leveler.clearance_split(), cell=0.02, over_min_pts=40)


def settle_legs(bus, acq, pct, *, tol=0.002, n=5, timeout=15.0):
    """Command both LACs to ``pct`` and wait until the sensor height holds
    within ``tol`` over ``n`` frames (the LACs report nothing back).  Fits
    the whole floor each frame (a LevelTracker refuses the jumps the legs
    make moving).  Returns the last (cloud, ab, GroundFrame)."""
    bus.set_lac_percent([pct, pct])
    hs, t0 = [], time.monotonic()
    while True:
        cloud, ab = acq.cloud(), acq.ab
        frame = GroundFrame.fit(cloud[np.einsum("ij,ij->i", cloud, cloud) > 0.09])
        hs = (hs + [frame.height])[-n:]
        if len(hs) == n and max(hs) - min(hs) < tol and time.monotonic() - t0 > 1.0:
            break
        if time.monotonic() - t0 > timeout:
            print(f"legs still moving after {timeout:.0f} s; starting anyway")
            break
    print(f"legs at {pct:.0f} %: sensor {frame.height * 1000:.0f} mm up "
          f"after {time.monotonic() - t0:.1f} s")
    return cloud, ab, frame


def step(cloud, tracker, terrain, clearance, leveler, geom, s, v, z_clip=0.15, max_dip=0.04,
         min_range=0.3, ab=None, over_ab=0):
    """One control update.  Returns (pct_by_side, debug, level_frame).
    Points within ``min_range`` of the lens are dropped: the car's own front
    and stray light around the lens show up there (the floor starts ~0.3 m
    out; ClearanceMap keeps what it saw of an obstacle from further back).  So are points more than
    ``max_dip`` below the floor, and wheel-path bins whose heights scatter:
    ghosts in a mirror, not ground.  With ``ab`` (each point's active
    brightness), points above the clearance split dimmer than ``over_ab``
    are dropped too: inside a tunnel, light bounced around under the roof
    put a faint false overhang 18-20 cm up (ab 3-19, 2026-11-02), while the
    floor at the edges of the view is too faint for that cutoff."""
    near = np.einsum("ij,ij->i", cloud, cloud) <= min_range ** 2
    cloud = cloud[~near]
    frame = tracker.update(cloud)
    g = frame.to_ground(cloud)
    keep = g[:, 2] >= -max_dip
    if ab is not None and over_ab:
        keep &= (g[:, 2] <= clearance.split) | (ab[~near] >= over_ab)
    g = g[keep]
    profs = wheel_profiles(g, geom.robot_geometry(), x_min=0.15, x_max=1.0,
                           x_bin=0.03, min_pts=6, z_clip=z_clip, max_spread=0.015)
    terrain.observe(s, profs)
    terrain.recenter(s)
    clearance.observe(s, g)
    clearance.recenter(s)
    roll = frame.roll_deg if tracker.ok else None
    pct, dbg = leveler.update(terrain, s, v, measured_roll_deg=roll, clearance=clearance)
    dbg["g"] = g                      # the filtered ground-frame cloud, for steering
    return pct, dbg, frame


def make_steerer(geom, args):
    return Steerer(track=args.turn_track, sensor_ahead=geom.sensor_ahead,
                   inner=geom.centre_half_y, lookahead=args.steer_lookahead)


class SeekFollower:
    """With --seek --steer, where to steer for the target while driving
    (Steerer.update's ``fallback``): on its middle line, so a ramp is driven
    along rather than across, offset so it passes at the aim -- but extended
    back towards the car by no more than ``reach_back`` beyond its near edge,
    since that multiplies any error in its angle, and a line steeper than
    ``max_slope`` isn't trusted at all.

    It sticks with the target it started on: each update looks only where
    that should be by now (``ds`` closer, within ``track_y`` of where it
    was sideways), and once it's out of view, or missed ``misses`` times
    running, it returns None for good.  It never chases the next thing
    ahead."""

    def __init__(self, geom, args, steerer, track_y=0.12, max_slope=0.3, misses=3,
                 reach_back=0.15):
        self.geom, self.args, self.steerer = geom, args, steerer
        self.track_y, self.max_slope, self.misses = track_y, max_slope, misses
        self.reach_back = reach_back
        self.last = None                  # (s, Target) when last seen
        self.done = False
        self._missed = 0

    def __call__(self, g, s):
        if self.done:
            return None
        a = self.args
        band, x_hi, near = g, a.seek_range, None
        if self.last is not None:
            s0, t0 = self.last
            near, x_hi = t0.x_near - (s - s0), t0.x_far - (s - s0) + 0.15
            if x_hi < 0.4:                # what's left of it is too near to see
                self.done = True
                return None
            band = g[np.abs(g[:, 1] - t0.y) < t0.width / 2 + self.track_y]
        t = find_target(band, x_range=(0.3, x_hi), min_height=a.seek_min_height)
        if t is not None and near is not None and t.x_near > max(near, 0.3) + 0.15:
            t = None                      # something further on, not it
        if t is None:
            self._missed += 1
            self.done = self.last is not None and self._missed >= self.misses
            return None
        self._missed, self.last = 0, (s, t)
        off = aim_offset(a.seek, self.geom.track)
        x = max(self.steerer.lookahead - self.geom.sensor_ahead, t.x_near - self.reach_back)
        line = target_line(g, t, min_height=a.seek_min_height)
        y = t.y if line is None or abs(line[1]) > self.max_slope else line[0] + line[1] * x
        return (x, y - off)


def dry_run(args) -> int:
    geom = CarGeometry()
    model = LacMap.placeholder(geom)
    truth = LacMap(pct=model.pct, height=model.height * args.model_error,
                   lac_sides=model.lac_sides, roll_lever=model.roll_lever)
    params = LevelParams(lookahead_s=args.lookahead, roll_ki=args.roll_ki,
                         nominal_pct=args.nominal)
    world = (passage_world if args.passage else seek_world(args.seek) if args.seek
             else clearance_world if args.clearance else tall_world if args.tall else demo_world)
    start = {"left": args.nominal, "right": args.nominal}
    if args.passage:
        # The car as it is now: camera 183 mm up at 0 %, 17.6 deg down.
        car = SimCar(geom, truth, world, sensor_above_legs=0.183 - truth.h(0.0),
                     sensor_pitch_deg=17.6, overhead=PASSAGE_OVERHEAD, posts=PASSAGE_POSTS,
                     pct=start,
                     drift_deg_m=args.drift, pos=(0.0, args.offset))
    else:
        car = SimCar(geom, truth, world, sensor_above_legs=0.2616 - truth.h(params.nominal_pct),
                     overhead=CLEARANCE_OVERHEAD if args.clearance else (),
                     mirror=MIRROR if args.mirror else (), pct=start,
                     drift_deg_m=args.drift)
    rng = np.random.default_rng(0)
    # As ground_calib.npz would be: the floor fitted with no mirror about.
    calib = GroundFrame.fit(dataclasses.replace(car, mirror=()).cloud(rng), rng=rng)
    tracker = LevelTracker(geom, calib)
    distance = args.distance
    if args.seek:
        look = look_for(lambda: car.cloud(rng, n=40000, x=(0.15, args.seek_range + 0.1),
                                          y=(-1.0, 1.0)), args, tracker, rng)
        spin = lambda dpsi: car.spin(dpsi * args.turn_track / 2)
        reach = seek_target(geom, car.pct, look, spin, args)
        if reach is None:
            return 1
        _a, b = car._car(*world.target)
        print(f"aim: it passes {b * 1000:+.0f} mm left of the centre line "
              f"(wanted {aim_offset(args.seek, geom.track) * 1000:+.0f}); "
              f"car turned {math.degrees(car.heading):+.1f} deg\n")
        distance = reach if distance is None else distance
    distance = 3.4 if distance is None else distance

    terrain = TerrainMap(geom.robot_geometry(), cell=0.02)
    # As the car would measure it at start-up on flat floor (see run()).
    leveler = ScissorLeveler(geom, model, params,
                             sensor_above_legs=car.pose()["height"] - model.h(car.pct["left"]))
    clearance = make_clearance(geom, leveler)
    guard = TooTallGuard(leveler) if args.stop_too_tall else None
    blind = BlindGuard(geom) if args.stop_blind else None
    stall = StallGuard() if args.stall_check else None
    car.stuck_at = args.stuck
    car.slew_pct_s = args.slew
    car.left_offset = args.left_offset / 1000
    car.leg_steer = args.leg_steer
    seen = []                             # clouds waiting out --latency
    # The same car with its legs held at nominal, for comparison.
    fixed = SimCar(geom, truth, world, sensor_above_legs=car.sensor_above_legs,
                   sensor_pitch_deg=car.sensor_pitch_deg, overhead=car.overhead,
                   mirror=car.mirror, pos=car.pos, heading=car.heading, pct=dict(car.pct),
                   drift_deg_m=car.drift_deg_m, posts=car.posts)
    steerer = make_steerer(geom, args) if args.steer else None
    follow = SeekFollower(geom, args, steerer) if args.seek and steerer else None

    body = BodyOdometry(geom, car.pct, slew_pct_s=car.slew_pct_s)

    dt, v = 1.0 / args.rate, args.speed
    print("   s    ground L/R mm   LAC L/R %    roll deg: passive  leveled  measured"
          "   clear mm: belly  top")
    worst_p = worst_l = worst_s = 0.0
    worst_c = {"belly": math.inf, "top": math.inf, "side": math.inf}
    worst_f = dict(worst_c)
    next_print = t = 0.0
    while car.odo < distance + 0.2 and car.s < distance:
        s = body.position(car.odo, t)
        worst_s = max(worst_s, abs(s - car.s))
        seen.append(car.cloud(rng))
        pct, dbg, frame = step(seen.pop(0) if len(seen) > args.latency else seen[0], tracker,
                               terrain, clearance, leveler,
                               geom, s, v, max_dip=args.max_dip)
        car.cmd = pct
        body.command(pct)
        stop = ((guard(terrain, s, clearance) if guard else None)
                or (blind(terrain, tracker, s) if blind else None)
                or (stall(dbg["g"], s) if stall else None))
        if stop:
            print(f"{car.s:5.2f}   {stop} (wheels at {car.odo:.2f} m)")
            break
        k = (steerer.update(dbg["g"], fallback=follow(dbg["g"], s) if follow else None,
                            ds=v * dt, feedforward=-geom.leg_curvature(body.pct) if args.leg_feedforward else 0.0)
             if steerer else 0.0)
        car.step(dt, v, k)
        fixed.step(dt, v)
        t += dt

        pose = car.pose()
        g = pose["wheel_ground"]
        gl, gr = sum(g["left"]) / 2, sum(g["right"]) / 2
        passive = math.degrees(math.atan((gl - gr) / truth.roll_lever))
        worst_p, worst_l = max(worst_p, abs(passive)), max(worst_l, abs(pose["roll_deg"]))
        c, f = car.clearance(), fixed.clearance()
        for k in worst_c:
            worst_c[k], worst_f[k] = min(worst_c[k], c[k]), min(worst_f[k], f[k])
        if car.s >= next_print:
            next_print += 0.1
            print(f"{car.s:5.2f}   {gl * 1000:+5.1f} {gr * 1000:+5.1f}   "
                  f"{car.pct['left']:5.1f} {car.pct['right']:5.1f}   "
                  f"{passive:+7.2f}  {pose['roll_deg']:+7.2f}  {frame.roll_deg:+7.2f}"
                  f"   {_mm(c['belly']):>15} {_mm(c['top']):>5}")
    print(f"\nworst roll: passive {worst_p:.2f} deg, leveled {worst_l:.2f} deg")
    print(f"body travel: wheels {car.odo:.3f} m, body {car.s:.3f} m; "
          f"worst estimate error {worst_s * 1000:.1f} mm")
    print(f"closest belly: legs fixed {_mm(worst_f['belly'])} mm, "
          f"controlled {_mm(worst_c['belly'])} mm")
    print(f"closest top:   legs fixed {_mm(worst_f['top'])} mm, "
          f"controlled {_mm(worst_c['top'])} mm   (negative = collision)")
    print(f"closest side:  unsteered {_mm(worst_f['side'])} mm, "
          f"{'steered' if steerer else 'this car'} {_mm(worst_c['side'])} mm; "
          f"heading at the end {math.degrees(car.heading):+.1f} deg, "
          f"{car.pos[1] * 1000:+.0f} mm left of the start line")
    return 0


def _mm(x):
    return "-" if math.isinf(x) else f"{x * 1000:+.0f}"


def run(args) -> int:
    import smbus2

    from tof_utils import AcqConfig, acquire
    from tof_utils.hardware import Drivetrain, MotorBus

    geom = CarGeometry()
    try:
        lacmap = LacMap.load(LAC_CALIB_PATH)
    except FileNotFoundError:
        if not args.placeholder_map:
            raise SystemExit(f"{LAC_CALIB_PATH} not found: run lac_sweep.py, "
                             "or pass --placeholder-map to use the guess")
        lacmap = LacMap.placeholder(geom)
    print(f"LAC map: {lacmap.source}; LAC 1/2 = {lacmap.lac_sides}")
    params = LevelParams(lookahead_s=args.lookahead, roll_ki=args.roll_ki,
                         nominal_pct=args.nominal)

    tracker = LevelTracker(geom, GroundFrame.load(CALIB_PATH))
    bus = MotorBus(bus=smbus2.SMBus(args.i2c_bus))
    first, acq = acquire(AcqConfig(ip=args.ip, frames=args.frames, fps=args.fps,
                                   min_ab=args.min_ab, with_ab=args.min_ab_over > args.min_ab))
    tracker.update(first)
    if not tracker.ok:
        # The calibration was taken with the legs elsewhere: start from the
        # floor this frame shows (it has to be flat to start anyway).
        tracker = LevelTracker(geom, GroundFrame.fit(first))
        tracker.update(first)
    if not tracker.ok:
        acq.close()
        raise SystemExit("can't see the floor beside the car: start on flat, clear floor")
    # Stopped from the other end of an ssh session (hang-up) or killed: stop
    # the wheels the same way Ctrl-C does, not by waiting out the watchdog.
    def _stop(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGHUP, _stop)
    signal.signal(signal.SIGTERM, _stop)
    bus.start()
    drive = Drivetrain(bus)
    cloud, ab, distance, s = first, acq.ab, args.distance, 0.0
    try:
        if args.seek:
            def fresh():
                acq.cloud()                   # may have been taken mid-turn
                return np.vstack([acq.cloud() for _ in range(3)])

            def spin(dpsi):                   # + = left: right wheel forward
                v = {"left": -args.turn_speed, "right": args.turn_speed}
                drive.drive_arc(dpsi * args.turn_track / 2, [v[w] for w in bus.wheel_sides])
                time.sleep(0.3)

            pct = dict(zip(lacmap.lac_sides, bus.lac_percent()))
            reach = seek_target(geom, pct, look_for(fresh, args, tracker), spin, args)
            if reach is None:
                return 1
            distance = reach if distance is None else distance
            cloud, ab = acq.cloud(), acq.ab
            tracker.update(cloud)
        distance = 3.4 if distance is None else distance
        # Parked on flat floor: the sensor height now, less the legs' height,
        # places the body for clearance.  The legs' height is only known from
        # the commands, so set them to the nominal and let them get there
        # first: started with the legs short of their commands, the body was
        # taken to sit 13 mm lower than it does, and a block it cleared by
        # 10 mm read as too tall (2026-11-02).
        cloud, ab, settled = settle_legs(bus, acq, args.nominal)
        tracker = LevelTracker(geom, settled)
        tracker.update(cloud)
        legs = np.mean([lacmap.h(u) for u in bus.lac_percent()])
        leveler = ScissorLeveler(geom, lacmap, params,
                                 sensor_above_legs=tracker.frame.height - legs)
        terrain = TerrainMap(geom.robot_geometry(), cell=0.02)
        clearance = make_clearance(geom, leveler)
        guard = TooTallGuard(leveler) if args.stop_too_tall else None
        blind = BlindGuard(geom) if args.stop_blind else None
        stall = StallGuard() if args.stall_check else None
        print(f"sensor {tracker.frame.height * 1000:.0f} mm up; belly "
              f"{(tracker.frame.height - geom.belly_below_sensor) * 1000:.0f} mm, top "
              f"{(tracker.frame.height + geom.top_above_sensor) * 1000:.0f} mm; "
              f"driving {distance:.2f} m")
        body = BodyOdometry(geom, dict(zip(lacmap.lac_sides, bus.lac_percent())))
        odo0 = drive.odometry()               # turning on the spot leaves a little
        steerer = make_steerer(geom, args) if args.steer else None
        follow = SeekFollower(geom, args, steerer) if args.seek and steerer else None
        s_last = 0.0
        print("   s    ground L/R mm   LAC L/R %   roll  pitch  height   ref pts   steer 1/m")
        drive.set_speed(args.speed)
        while s < distance:
            drive.feed()
            s = body.position(drive.odometry() - odo0, time.monotonic())
            pct, dbg, frame = step(cloud, tracker, terrain, clearance, leveler, geom, s,
                                   args.speed, max_dip=args.max_dip, ab=ab,
                                   over_ab=args.min_ab_over)
            bus.set_lac_percent(leveler.channels(pct))
            body.command(pct)
            stop = ((guard(terrain, s, clearance) if guard else None)
                    or (blind(terrain, tracker, s) if blind else None)
                    or (stall(dbg["g"], s) if stall else None))
            if stop:
                drive.stop()
                print(f"{s:5.2f}   {stop}")
                break
            if steerer:
                steerer.update(dbg["g"], fallback=follow(dbg["g"], s) if follow else None,
                               ds=max(0.0, s - s_last),
                               feedforward=-geom.leg_curvature(body.pct) if args.leg_feedforward else 0.0)
                drive.set_speeds(steerer.speeds(args.speed))
            else:
                drive.feed()
            s_last = s
            m = frame.meta
            print(f"{s:5.2f}   {dbg['ground']['left'] * 1000:+5.1f} "
                  f"{dbg['ground']['right'] * 1000:+5.1f}   "
                  f"{pct['left']:5.1f} {pct['right']:5.1f}  "
                  f"{frame.roll_deg:+5.2f} {frame.pitch_deg:5.1f}  {frame.height * 1000:5.1f}"
                  f"   {m.get('n_left', '-')}/{m.get('n_right', '-')}"
                  + (f"   {steerer.curvature:+5.2f} {steerer.source}"
                     + (f" ({steerer.target[0]:.2f}, {steerer.target[1] * 1000:+.0f} mm)"
                        if steerer.target else "") if steerer else "")
                  + ("" if tracker.ok else "  (no level ref)"))
            cloud, ab = acq.cloud(), acq.ab
    except KeyboardInterrupt:
        print("\ninterrupted")
    finally:
        bus.shutdown()
        acq.close()
    print(f"stopped: wheels {drive.odometry():.2f} m, body ~{s:.2f} m; "
          "LACs left at their last position")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dry-run", action="store_true",
                    help="simulated car and scripted obstacles; no camera or MCU")
    ap.add_argument("--distance", type=float,
                    help="metres (default 3.4, or with --seek just past the target)")
    ap.add_argument("--speed", type=float, default=0.03, help="m/s")
    ap.add_argument("--nominal", type=float, default=70.0,
                    help="LAC %% to ride at on flat floor (0 rides low throughout)")
    ap.add_argument("--lookahead", type=float, default=0.5,
                    help="s; lead for actuator and pipeline lag")
    ap.add_argument("--roll-ki", type=float, default=0.05,
                    help="integral trim on measured roll; 0 = feed-forward only")
    ap.add_argument("--rate", type=float, default=10.0, help="dry run: updates per second")
    ap.add_argument("--model-error", type=float, default=1.0,
                    help="dry run: true leg travel / modelled leg travel")
    ap.add_argument("--tall", action="store_true",
                    help="dry run: an obstacle too tall to level (stops with --stop-too-tall)")
    ap.add_argument("--clearance", action="store_true",
                    help="dry run: a ramp under one side, a block between the wheels, a bar overhead")
    ap.add_argument("--stop-too-tall", action="store_true",
                    help="stop before ground the legs can't level or the body can't clear")
    ap.add_argument("--steer", action="store_true",
                    help="steer for the middle of a passage (posts or walls either side)")
    ap.add_argument("--steer-lookahead", type=float, default=0.3,
                    help="m ahead of the axle midpoint to steer for (shorter: sharper)")
    ap.add_argument("--passage", action="store_true",
                    help="dry run: the roof on legs, 309 mm between them (use --nominal 0)")
    ap.add_argument("--drift", type=float, default=0.0,
                    help="dry run: the car's heading creeps this many deg per m (+ = left)")
    ap.add_argument("--offset", type=float, default=0.0,
                    help="dry run, --passage: start this many m left of the line")
    ap.add_argument("--stall-check", action="store_true",
                    help="stop when the wheels turn but what's ahead doesn't come closer")
    ap.add_argument("--slew", type=float, default=60.0,
                    help="dry run: how fast the simulated actuators move, %% of stroke per s")
    ap.add_argument("--latency", type=int, default=0,
                    help="dry run: the controller sees each frame this many updates late")
    ap.add_argument("--left-offset", type=float, default=0.0,
                    help="dry run: mm the car's left side sits higher with equal LACs")
    ap.add_argument("--leg-feedforward", action="store_true",
                    help="steer against CarGeometry.leg_curvature (unconfirmed)")
    ap.add_argument("--leg-steer", type=float, default=0.0,
                    help="dry run: how much the simulated car turns from uneven legs (1 = fully)")
    ap.add_argument("--stuck", type=float,
                    help="dry run: the body sticks at this travel (m); the wheels keep turning")
    ap.add_argument("--mirror", action="store_true",
                    help="dry run: a mirror on the floor from 1.4 m on")
    ap.add_argument("--max-dip", type=float, default=0.04,
                    help="m; points further below the floor are dropped (mirror ghosts)")
    ap.add_argument("--stop-blind", action="store_true",
                    help="stop when the ground ahead or the floor beside the car can't be seen")
    ap.add_argument("--seek", choices=AIMS,
                    help="first turn to put the nearest obstacle between the wheels "
                         "(centre) or under one side's wheels")
    ap.add_argument("--seek-range", type=float, default=2.5,
                    help="m; look for a target no further ahead than this")
    ap.add_argument("--seek-min-height", type=float, default=0.02,
                    help="m above the floor that counts as an obstacle")
    ap.add_argument("--aim-tol", type=float, default=0.015,
                    help="m; lined up when the target will pass this close to the aim")
    ap.add_argument("--max-turns", type=int, default=6)
    ap.add_argument("--turn-speed", type=float, default=0.03, help="m/s of each wheel")
    ap.add_argument("--turn-track", type=float, default=CarGeometry().track,
                    help="m; effective track for turning (larger if the car turns "
                         "less than asked)")
    ap.add_argument("--placeholder-map", action="store_true",
                    help="drive with the guessed LAC map if lac_calib.npz is missing")
    ap.add_argument("--ip", default="aditof")
    ap.add_argument("--frames", type=int, default=1, help="frames merged per update")
    ap.add_argument("--fps", type=int, default=10)
    ap.add_argument("--min-ab", type=int, default=15,
                    help="drop pixels dimmer than this (false points at edges read 3-10)")
    ap.add_argument("--min-ab-over", type=int, default=25,
                    help="and overhead points dimmer than this (light bounced around in "
                         "a tunnel read 3-19); <= --min-ab turns it off")
    ap.add_argument("--i2c-bus", type=int, default=2)
    args = ap.parse_args()
    t = time.perf_counter()
    rc = dry_run(args) if args.dry_run else run(args)
    if args.dry_run:
        print(f"({time.perf_counter() - t:.1f} s)")
    return rc


if __name__ == "__main__":
    raise SystemExit(main())
