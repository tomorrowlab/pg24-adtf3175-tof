"""Ride model and leveling for the scissor-leg car.  DRAFT.

The mechanism (photos and measurements, 2026-10-27):

  * Each side's front and rear legs pivot on the chassis and are geared
    together, so they splay symmetrically.  One Actuonix LAC per side spans
    the leg tops: **each LAC sets one side's ride height** (extend = taller).
    Controllable: ride height and roll.  Pitch is passive -- it follows the
    ground under the front and rear wheels.
  * Splaying changes the wheelbase: 0.40 m at 0 % stroke, 0.335 m at 40 %,
    0.21 m at 100 %.
    The contact midpoint stays under the chassis, so the sensor stays
    ``sensor_ahead`` in front of it.

Level comes from the **floor beside the car**: the ground left and right of
the wheel paths (with a margin) is assumed flat.  The camera is fixed to the
chassis, so each frame :class:`LevelTracker` refits that floor and gets the
true-level frame -- and with it the chassis' actual roll, pitch and height --
however the car is tilted.  Wheel-path heights are then measured against the
real floor, not against a tilted chassis.

:class:`ScissorLeveler` turns the mapped ground under each side's two wheels
into a leg height per side: the chassis holds level in roll and rides at a
height that follows sustained ground changes over a set distance but not
short bumps.  Optionally a slow integral trim on the *measured* roll mops up
model error.  Given a :class:`~tof_utils.terrain.ClearanceMap`, it also
raises the ride over clutter between the wheels and lowers it under
overhangs, using the body's size in :class:`CarGeometry`.
:class:`LacMap` converts leg height to LAC percent; measure it with
``lac_sweep.py``.  Until then it is a linear PLACEHOLDER.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from .ground import GroundFrame, build_transform
from .terrain import SIDES, RobotGeometry


# --------------------------------------------------------------------------- #
# Geometry                                                                    #
# --------------------------------------------------------------------------- #

@dataclass
class CarGeometry:
    """Measured 2026-10-27.  Metres; LAC positions in percent of stroke."""

    track: float = 0.23              # left to right tyre centres
    sensor_ahead: float = 0.10       # sensor ahead of the axle midpoint (centred in Y)
    camera_yaw_deg: float = 0.0      # camera points this far left (+) of the travel; within
                                     # ~1 deg of 0 (2026-10-30: scans before and after reversing
                                     # 0.2 m, fitted for rotation and shift)
    tyre_width: float = 0.025
    ref_margin: float = 0.05         # level reference starts this far outside the tyres
    # (LAC %, wheelbase), measured 2026-10-30
    wheelbase_pts: tuple = ((0.0, 0.40), (40.0, 0.335), (100.0, 0.21))
    lac_min: float = 0.0             # 0 % fully retracts (checked on the car 2026-10-29)
    lac_max: float = 100.0
    lac_sides: tuple = ("right", "left")   # side driven by LAC 1, LAC 2 (lac_sweep.py, 2026-10-27)
    # The body, for clearance, from the lens (measured 2026-10-30).
    belly_below_sensor: float = 0.076  # lowest point of the body between the wheels
    top_above_sensor: float = 0.064    # highest point of the car (top of the camera)
    front_of_sensor: float = 0.020     # front of the car ahead of the lens
    rear_of_sensor: float = 0.226      # back of the car behind the lens
    body_width: float = 0.27           # widest, wheel to wheel
    centre_margin: float = 0.02        # floor clutter is looked for this far inside the tyres

    def wheelbase(self, pct: float) -> float:
        """Wheelbase at LAC position ``pct``.  Linear between the measured
        points; the linkage isn't linear, so this is approximate in between."""
        u, wb = zip(*self.wheelbase_pts)
        return float(np.interp(pct, u, wb))

    def leg_curvature(self, pct_by_side) -> float:
        """UNCONFIRMED model of the curvature (1/m, + = left) the legs steer the
        car into when the sides differ: the shorter side's front wheel sits
        back and its rear wheel forward, as if both axles skewed.  On the car
        (2026-10-30) the left side raised went with left turns, three runs out
        of three, but each wheel rolls along the chassis, so position alone
        shouldn't steer it; measure before relying on this."""
        wl, wr = (self.wheelbase(pct_by_side[side]) for side in ("left", "right"))
        return (wr - wl) / (self.track * (wl + wr) / 2)

    @property
    def ref_inner_y(self) -> float:
        """|Y| beyond which the floor is the level reference."""
        return self.track / 2 + self.tyre_width / 2 + self.ref_margin

    @property
    def body_front(self) -> float:
        """Body extent ahead of the axle midpoint."""
        return self.sensor_ahead + self.front_of_sensor

    @property
    def body_rear(self) -> float:
        """Body extent behind the axle midpoint."""
        return self.rear_of_sensor - self.sensor_ahead

    @property
    def centre_half_y(self) -> float:
        """|Y| inside which floor clutter has to pass under the belly."""
        return self.track / 2 - self.tyre_width / 2 - self.centre_margin

    def robot_geometry(self, pct: float = 70.0) -> RobotGeometry:
        """The :class:`RobotGeometry` the wheel-path sampling and
        :class:`~tof_utils.terrain.TerrainMap` use."""
        return RobotGeometry(track=self.track, wheelbase=self.wheelbase(pct),
                             camera_offset=0.0, sensor_ahead=self.sensor_ahead,
                             strip=0.05, tyre_width=self.tyre_width)


@dataclass
class LacMap:
    """Leg height (m, relative) as a function of LAC percent; monotonic.

    Only differences matter: the zero is arbitrary.  ``roll_lever`` is the
    lateral distance over which a side-height difference tilts the chassis
    (the track, unless the sweep says otherwise).  ``level_roll_deg`` is the
    roll the camera reads with both LACs equal on flat floor: the chassis is
    taken to be level there, so this is the camera's mounting roll.
    """

    pct: np.ndarray
    height: np.ndarray
    lac_sides: tuple = ("right", "left")
    roll_lever: float = 0.23
    level_roll_deg: float = 0.0
    source: str = "placeholder"

    @classmethod
    def placeholder(cls, geom: CarGeometry | None = None) -> "LacMap":
        """PLACEHOLDER: 65 mm of leg height over 40-100 %, linear.  Run
        ``lac_sweep.py`` and load its file instead."""
        geom = geom or CarGeometry()
        return cls(pct=np.array([geom.lac_min, geom.lac_max]), height=np.array([0.0, 0.065]),
                   lac_sides=geom.lac_sides, roll_lever=geom.track)

    def h(self, pct) -> float:
        return float(np.interp(pct, self.pct, self.height))

    def u(self, h) -> float:
        return float(np.interp(h, self.height, self.pct))

    def save(self, path) -> None:
        np.savez(path, pct=self.pct, height=self.height,
                 lac_sides=np.array(self.lac_sides), roll_lever=self.roll_lever,
                 level_roll_deg=self.level_roll_deg, source=self.source)

    @classmethod
    def load(cls, path) -> "LacMap":
        z = np.load(Path(path), allow_pickle=False)
        return cls(pct=z["pct"], height=z["height"],
                   lac_sides=tuple(str(s) for s in z["lac_sides"]),
                   roll_lever=float(z["roll_lever"]),
                   level_roll_deg=float(z["level_roll_deg"]) if "level_roll_deg" in z else 0.0,
                   source=str(z["source"]))


@dataclass
class BodyOdometry:
    """The body's travel -- the axle midpoint, the ``s`` the maps and the
    leveler use -- from the driven wheels' odometry.

    The front wheels are driven and the rear ones roll free, so while the
    legs splay the front contacts hold their place and the body moves
    against them by half the change in wheelbase: lowering pulls it back,
    raising carries it forward.  The LACs report nothing, so where the legs
    are is estimated from the commands, slewing at ``slew_pct_s`` (a guess
    until timed on the car).
    """

    geom: CarGeometry
    pct: dict                        # where the legs are now, by side
    slew_pct_s: float = 60.0

    def __post_init__(self):
        self.pct = dict(self.pct)
        self._cmd = dict(self.pct)
        self._wb0 = self.wheelbase()
        self._t = None

    def wheelbase(self) -> float:
        return float(np.mean([self.geom.wheelbase(self.pct[side]) for side in SIDES]))

    def command(self, pct_by_side) -> None:
        """The LAC targets just sent, by side."""
        self._cmd = dict(pct_by_side)

    def position(self, wheel_odo: float, t: float) -> float:
        """Body travel (m) for front-axle odometry ``wheel_odo`` at time
        ``t`` (s, any monotonic clock)."""
        dt = 0.0 if self._t is None else max(0.0, t - self._t)
        self._t = t
        step = self.slew_pct_s * dt
        for side in SIDES:
            err = self._cmd[side] - self.pct[side]
            self.pct[side] += float(np.clip(err, -step, step))
        return wheel_odo - (self.wheelbase() - self._wb0) / 2


# --------------------------------------------------------------------------- #
# Level reference: the floor beside the car                                   #
# --------------------------------------------------------------------------- #

def _fit_plane_ls(pts):
    """Least-squares plane through ``pts``: ``(normal, offset)`` oriented so the
    sensor (origin) is on the +normal side, like :func:`fit_plane`."""
    c = pts.mean(axis=0)
    _u, _s, vt = np.linalg.svd(pts - c, full_matrices=False)
    n = vt[-1] / np.linalg.norm(vt[-1])
    off = float(-n @ c)
    if off < 0:
        n, off = -n, -off
    return n, off


class LevelTracker:
    """Per-frame true-level frame from the floor left and right of the car.

    Starts from a full-floor calibration (``ground_calib.npz``), then each
    frame takes the points that, in the current estimate, lie outside the
    wheel paths and near the floor, and refits a plane through them.  Needs
    returns on both sides; otherwise it keeps the last estimate.

    The fit is trimmed: points more than ``trim_m`` off it are dropped and it
    is refitted.  It is refused -- the last estimate kept -- if under
    ``min_kept`` of the points lie on it, if what's left covers less than
    ``min_span_m`` front to back, or if it moved more than ``max_jump_m`` /
    ``max_jump_deg`` from the last estimate (limits that widen by
    ``jump_growth`` per refused frame, up to ``max_slack`` times, so the
    floor can be picked up again after the legs moved meanwhile).  The
    first refit isn't held to the calibration that way: the legs may not
    be where they were when it was taken.  Floor
    beside the car under a mirror returns only ghosts spread below it, and
    without these the fit tilts towards them and walks off.
    """

    def __init__(self, geom: CarGeometry, initial: GroundFrame, *,
                 x_range=(0.15, 1.2), band=0.03, min_pts_side=200,
                 forward_axis="z", trim_m=0.01, min_kept=0.6, min_span_m=0.4,
                 max_jump_m=0.03, max_jump_deg=3.0, jump_growth=0.2, max_slack=2.5):
        self.geom = geom
        self.frame = initial.yawed(geom.camera_yaw_deg)
        self.x_range = x_range
        self.band = band
        self.min_pts_side = min_pts_side
        self.forward_axis = forward_axis
        self.trim_m, self.min_kept, self.min_span_m = trim_m, min_kept, min_span_m
        self.max_jump_m, self.max_jump_deg = max_jump_m, max_jump_deg
        self.jump_growth, self.max_slack = jump_growth, max_slack
        self.ok = False                  # last update refitted the plane
        self.refused = ""                # why it didn't, if it had the points
        self._lost = 0                   # updates since the last refit
        self._locked = False             # refitted at least once

    def update(self, cloud_sensor) -> GroundFrame:
        g = self.frame.to_ground(cloud_sensor)
        y_in = self.geom.ref_inner_y
        near = ((np.abs(g[:, 2]) < self.band)
                & (g[:, 0] > self.x_range[0]) & (g[:, 0] < self.x_range[1]))
        left, right = near & (g[:, 1] > y_in), near & (g[:, 1] < -y_in)
        self.ok, self.refused = False, ""
        if left.sum() < self.min_pts_side or right.sum() < self.min_pts_side:
            self._lost += 1
            return self.frame
        sel = left | right
        pts, is_left, x = np.asarray(cloud_sensor)[sel], left[sel], g[sel, 0]
        keep = np.ones(len(pts), bool)
        for _ in range(3):
            normal, offset = _fit_plane_ls(pts[keep])
            resid = pts @ normal + offset
            keep = np.abs(resid) < self.trim_m
            if keep.sum() < 3:
                break
        n_l, n_r = int((keep & is_left).sum()), int((keep & ~is_left).sum())
        R, t, diag = build_transform(normal, offset, self.forward_axis)
        meta = {**diag, "n_left": n_l, "n_right": n_r,
                "rms_mm": float(np.sqrt(np.mean(resid[keep] ** 2)) * 1000) if keep.any() else 0.0}
        new = GroundFrame(R=R, t=t, meta=meta).yawed(self.geom.camera_yaw_deg)
        slack = min(self.max_slack, 1 + self.jump_growth * self._lost)
        jump = abs(new.height - self.frame.height)
        tilt = max(abs(new.pitch_deg - self.frame.pitch_deg),
                   abs(new.roll_deg - self.frame.roll_deg))
        span = float(np.ptp(x[keep])) if keep.any() else 0.0
        if keep.mean() < self.min_kept or min(n_l, n_r) < self.min_pts_side:
            self.refused = f"only {keep.mean():.0%} of the points on a plane"
        elif span < self.min_span_m:
            self.refused = f"floor seen over only {span:.2f} m"
        elif self._locked and (jump > self.max_jump_m * slack
                               or tilt > self.max_jump_deg * slack):
            self.refused = f"jumped {jump * 1000:.0f} mm / {tilt:.1f} deg"
        if self.refused:
            self._lost += 1
            return self.frame
        self.ok, self._lost, self._locked = True, 0, True
        self.frame = new
        return self.frame


# --------------------------------------------------------------------------- #
# Controller                                                                  #
# --------------------------------------------------------------------------- #

@dataclass
class LevelParams:
    lookahead_s: float = 0.5        # actuator + pipeline lag to lead by
    nominal_pct: float = 70.0       # leg setting on flat ground
    follow_length_m: float = 0.6    # ride height follows ground changes longer than ~this
    roll_ki: float = 0.05           # per-update fraction of measured roll error trimmed out
                                    # (0.2 hunted on the car, +-7.5 mm every ~4 s, 2026-10-30)
    trim_limit_m: float = 0.015
    roll_deadband_deg: float = 0.5
    absorb_margin: float = 0.9      # stop for side differences past this fraction of leg travel
    min_extent_m: float = 0.04      # ...seen over at least this much travel
    clear_margin_m: float = 0.01    # kept between the body and what it rides over or under
    clear_lead_m: float = 0.40      # head for the clearance height this far before the body gets
                                    # there: time to move, and to look again from the new height


@dataclass
class ScissorLeveler:
    """Per-side leg heights that keep the chassis level in roll.

    For each side the ground under its front and rear wheels (where they'll
    be after ``lookahead_s``) is averaged; that side's leg is set to
    ``ride - ground`` so both sides' chassis edges sit at the same height.
    ``ride`` is the nominal leg height plus the mean ground, low-passed over
    distance, so a short bump is absorbed by the legs while a plateau is
    followed and the stroke recentres.  When the command won't fit in the
    stroke both sides shift together (roll first); when even that can't
    work, each side clamps.

    With a :class:`~tof_utils.terrain.ClearanceMap`, the ride is then raised
    so the belly clears floor clutter between the wheels, or lowered so the
    top clears an overhang, from ``clear_lead_m`` before the body reaches it
    until it has passed.  Clearance comes before roll: while it binds, each
    side clamps rather than both shifting.  ``sensor_above_legs`` (sensor
    height on flat floor minus the :class:`LacMap` leg height) places the
    body; without it, or without a map, clearance is ignored.
    """

    geom: CarGeometry
    lacmap: LacMap
    params: LevelParams = field(default_factory=LevelParams)
    sensor_above_legs: float | None = None

    _ride_ground: float | None = field(default=None, init=False)
    _last_s: float | None = field(default=None, init=False)
    _trim: float = field(default=0.0, init=False)      # +: right side up, left down
    _pct: dict = field(default_factory=dict, init=False)
    _ground: dict = field(default_factory=dict, init=False)

    def update(self, terrain, s: float, v: float, measured_roll_deg=None, clearance=None):
        """``(pct_by_side, debug)``.  ``measured_roll_deg``: chassis roll from
        :class:`LevelTracker` (positive = right side down), or None.
        ``clearance``: a :class:`~tof_utils.terrain.ClearanceMap`, or None."""
        p = self.params
        p_mid = s + max(0.0, v) * p.lookahead_s
        ground = {}
        for side in SIDES:
            wb = self.geom.wheelbase(self._pct.get(side, p.nominal_pct))
            zs = [terrain.height(side, p_mid + dx) for dx in (wb / 2, -wb / 2)]
            zs = [z for z in zs if not math.isnan(z)]
            # Unseen ground (e.g. under the rear wheels at the start) is taken
            # to be what it was, or the calibrated floor.
            ground[side] = float(np.mean(zs)) if zs else self._ground.get(side, 0.0)
        self._ground = ground

        mean_g = (ground["left"] + ground["right"]) / 2
        ds = 0.0 if self._last_s is None else max(0.0, s - self._last_s)
        self._last_s = s
        if self._ride_ground is None:
            self._ride_ground = mean_g
        else:
            k = 1 - math.exp(-ds / p.follow_length_m)
            self._ride_ground += k * (mean_g - self._ride_ground)

        roll = (None if measured_roll_deg is None
                else measured_roll_deg - self.lacmap.level_roll_deg)
        if roll is not None and abs(roll) > p.roll_deadband_deg:
            err = self.lacmap.roll_lever * math.tan(math.radians(roll))
            self._trim = float(np.clip(self._trim + p.roll_ki * err,
                                       -p.trim_limit_m, p.trim_limit_m))

        # The chassis line: ground + leg height, the same on both sides when level.
        line = self.lacmap.h(p.nominal_pct) + self._ride_ground
        # Lowering lengthens the wheelbase and pulls the body back (see
        # BodyOdometry), so hold the clearance until the body is past by
        # as much as that can be.
        settle_back = (self.geom.wheelbase(self.geom.lac_min)
                       - self.geom.wheelbase(self.geom.lac_max)) / 2
        line_lo, line_hi = self.clear_limits(
            clearance, s - self.geom.body_rear - settle_back,
            s + self.geom.body_front + max(0.0, v) * p.lookahead_s + p.clear_lead_m)
        clear = line_lo > line or line_hi < line
        line = max(line_lo, line) if line_lo > line_hi else float(np.clip(line, line_lo, line_hi))
        want = {side: line - ground[side] for side in SIDES}
        want["right"] += self._trim / 2
        want["left"] -= self._trim / 2

        lo, hi = self.lacmap.h(self.geom.lac_min), self.lacmap.h(self.geom.lac_max)
        shift = 0.0
        if clear:
            pass
        elif max(want.values()) > hi:
            shift = hi - max(want.values())
        elif min(want.values()) < lo:
            shift = lo - min(want.values())
        want = {k: float(np.clip(w + shift, lo, hi)) for k, w in want.items()}
        # Clearance before roll: neither side's edge goes past the limits,
        # even if that leaves the chassis tilted (levelling at the bottom of
        # the stroke would otherwise lift the low side into the overhang).
        for k in SIDES:
            w = min(max(want[k], line_lo - ground[k]), line_hi - ground[k])
            want[k] = float(np.clip(w, lo, hi))
        self._pct = {side: self.lacmap.u(want[side]) for side in SIDES}

        debug = {"ground": ground, "ride_ground": self._ride_ground,
                 "trim": self._trim, "shift": shift, "leg": want,
                 "line_lo": line_lo, "line_hi": line_hi, "clear": clear}
        return dict(self._pct), debug

    def clear_limits(self, clearance, p_lo: float, p_hi: float, margin=None):
        """``(lo, hi)`` on the chassis line for the body to clear what the
        map has between travel positions ``p_lo`` and ``p_hi`` by ``margin``
        (default ``clear_margin_m``); unbounded where nothing is mapped."""
        if clearance is None or self.sensor_above_legs is None:
            return -math.inf, math.inf
        g = self.geom
        m = self.params.clear_margin_m if margin is None else margin
        floor = clearance.floor_top(p_lo, p_hi)
        over = clearance.overhang(p_lo, p_hi)
        lo = (-math.inf if math.isnan(floor)
              else floor + m - (self.sensor_above_legs - g.belly_below_sensor))
        hi = (math.inf if math.isnan(over)
              else over - m - (self.sensor_above_legs + g.top_above_sensor))
        return lo, hi

    def clearance_split(self) -> float:
        """Height between floor clutter and overhang for a
        :class:`~tof_utils.terrain.ClearanceMap`: the middle of the body's
        height at the nominal leg setting."""
        sensor = self.sensor_above_legs + self.lacmap.h(self.params.nominal_pct)
        return sensor + (self.geom.top_above_sensor - self.geom.belly_below_sensor) / 2

    def check_ahead(self, terrain, s: float, horizon: float = 1.2, clearance=None):
        """The nearest place ahead the car can't get through, or None.

        Scans chassis positions from ``s`` to ``s + horizon`` over the mapped
        ground.  At each, the difference between the left and right sides'
        ground (each the mean under its front and rear wheel) has to fit in
        the leg travel; a difference common to both sides only raises the
        ride.  With a ``clearance`` map, the body also has to fit between the
        floor clutter and the overhang over its length, within the legs'
        reach (touching counts as fitting: ``clear_margin_m`` is what the
        controller aims for, not a reason to stop).  Returns ``(position, reason)`` for the first stretch longer
        than ``min_extent_m`` where it doesn't fit.
        """
        p = self.params
        lo, hi = self.lacmap.h(self.geom.lac_min), self.lacmap.h(self.geom.lac_max)
        limit = p.absorb_margin * (hi - lo)
        wb = {side: self.geom.wheelbase(self._pct.get(side, p.nominal_pct)) for side in SIDES}
        run_start = None
        for q in np.arange(s, s + horizon, terrain.cell):
            g = {}
            for side in SIDES:
                zs = [terrain.height(side, q + dx) for dx in (wb[side] / 2, -wb[side] / 2)]
                g[side] = float(np.mean(zs)) if not any(math.isnan(z) for z in zs) else math.nan
            reason = None
            diff = abs(g["left"] - g["right"])
            if not math.isnan(diff) and diff > limit:
                reason = f"{diff * 1000:.0f} mm left/right difference is more than the legs can level"
            mean_g = 0.0 if math.isnan(diff) else (g["left"] + g["right"]) / 2
            line_lo, line_hi = self.clear_limits(
                clearance, q - self.geom.body_rear, q + self.geom.body_front, margin=0.0)
            if line_lo > mean_g + hi:
                reason = f"needs {(line_lo - mean_g - hi) * 1000:.0f} mm more lift than the legs have"
            elif line_hi < mean_g + lo:
                reason = f"needs {(mean_g + lo - line_hi) * 1000:.0f} mm lower than the legs go"
            elif line_lo > line_hi:
                reason = (f"the gap is {(line_lo - line_hi) * 1000:.0f} mm too small "
                          "to fit the body between floor and overhang")
            if reason:
                run_start = q if run_start is None else run_start
                if q - run_start >= p.min_extent_m:
                    return float(run_start), reason
            else:
                run_start = None
        return None

    def channels(self, pct_by_side) -> list:
        """Order per-side percentages as (LAC 1, LAC 2)."""
        return [pct_by_side[side] for side in self.lacmap.lac_sides]


# --------------------------------------------------------------------------- #
# Simulated car, for dry runs                                                 #
# --------------------------------------------------------------------------- #

def _box(o):
    """An overhead box as (x0, x1, z_bottom, z_top, y0, y1); y defaults to +-0.5 m."""
    return tuple(o) if len(o) == 6 else (*o, -0.5, 0.5)


@dataclass
class SimCar:
    """Kinematics of the scissor car on a world ``z = world(x, y)``: actuator
    slew, per-side heights, passive pitch, and the sensor pose that results.

    The axle midpoint sits at world ``pos`` facing ``heading`` (rad, + = left
    of world X); driving moves it along the heading and :meth:`spin` turns
    it on the spot.  Starting at the origin facing +X, world X is the travel
    ``s``."""

    geom: CarGeometry
    lacmap: LacMap                    # the *true* linkage
    world: object
    sensor_pitch_deg: float = 30.0    # on flat ground
    sensor_above_legs: float = 0.0    # sensor height = mean side height + this
    slew_pct_s: float = 60.0          # ~30 mm/s of stroke
    overhead: tuple = ()              # (x0, x1, z_bottom, z_top[, y0, y1]) boxes over the floor
    fov_deg: float = 75.0             # camera field of view, square
    turn_eff: float = 0.7             # fraction of the two-wheel turn a spin gets (skid)
    turn_pivot: float | None = None   # spins about this far ahead of the axle midpoint;
                                      # None = the front axle
    mirror: tuple = ()                # (x0, x1, y0, y1) patches of mirror on the floor
    drift_deg_m: float = 0.0          # heading creep per metre driven, + = left (skid)
    left_offset: float = 0.0          # the left side sits this much higher (m) with equal LACs
    leg_steer: float = 0.0            # fraction of CarGeometry.leg_curvature the car follows
    stuck_at: float | None = None     # the body sticks once it gets this far; the wheels slip on
    posts: tuple = ()                 # (x0, x1, y0, y1, z_top) boxes standing on the floor, whose
                                      # sides the camera sees (the world height map has no sides)
    pct: dict = field(default_factory=lambda: {"left": 70.0, "right": 70.0})
    s: float = 0.0                    # body travel (axle midpoint)
    odo: float = 0.0                  # driven (front) wheels' travel
    pos: tuple = (0.0, 0.0)           # axle midpoint, world
    heading: float = 0.0

    def __post_init__(self):
        self.cmd = dict(self.pct)
        self._wb0 = self._wheelbase()

    def _wheelbase(self) -> float:
        return float(np.mean([self.geom.wheelbase(self.pct[side]) for side in SIDES]))

    def _w(self, a, b):
        """Car-frame points (``a`` ahead of the axle midpoint, ``b`` left) in
        world coordinates."""
        c, s = math.cos(self.heading), math.sin(self.heading)
        a, b = np.asarray(a, float), np.asarray(b, float)
        return self.pos[0] + c * a - s * b, self.pos[1] + s * a + c * b

    def _car(self, x, y):
        """World points in the car frame (the inverse of :meth:`_w`)."""
        c, s = math.cos(self.heading), math.sin(self.heading)
        dx, dy = np.asarray(x, float) - self.pos[0], np.asarray(y, float) - self.pos[1]
        return c * dx + s * dy, -s * dx + c * dy

    def step(self, dt: float, v: float, curvature: float = 0.0) -> None:
        """Drive the front wheels ``v * dt``; the body follows them less half
        the change in wheelbase (see :class:`BodyOdometry`).  Steering for
        ``curvature`` (1/m, + = left) gets ``turn_eff`` of it, plus the
        ``drift_deg_m`` creep."""
        if self.stuck_at is not None and self.s >= self.stuck_at:
            self.odo += v * dt                # wheels spin, body stays
            return
        self.heading += (curvature * self.turn_eff + math.radians(self.drift_deg_m)
                         + self.leg_steer * self.geom.leg_curvature(self.pct)) * v * dt
        s0 = self.s
        self.odo += v * dt
        for side in SIDES:
            err = self.cmd[side] - self.pct[side]
            self.pct[side] += float(np.clip(err, -self.slew_pct_s * dt, self.slew_pct_s * dt))
        self.s = self.odo - (self._wheelbase() - self._wb0) / 2
        d = self.s - s0
        self.pos = (self.pos[0] + d * math.cos(self.heading),
                    self.pos[1] + d * math.sin(self.heading))

    def spin(self, wheel_m: float) -> None:
        """Turn on the spot, the front wheels running ``wheel_m`` in opposite
        directions (+ = left turn).  The car turns ``turn_eff`` of what a
        two-wheel axle would, about ``turn_pivot``."""
        a = self._wheelbase() / 2 if self.turn_pivot is None else self.turn_pivot
        px, py = self._w(a, 0.0)
        self.heading += 2 * wheel_m / self.geom.track * self.turn_eff
        self.pos = (float(px - a * math.cos(self.heading)),
                    float(py - a * math.sin(self.heading)))

    def wheel_ground(self) -> dict:
        y = {"left": self.geom.track / 2, "right": -self.geom.track / 2}
        out = {}
        for side in SIDES:
            wb = self.geom.wheelbase(self.pct[side])
            out[side] = tuple(float(self.world(*self._w([a], [y[side]]))[0])
                              for a in (wb / 2, -wb / 2))
        return out

    def pose(self) -> dict:
        """Chassis roll / pitch (deg) and sensor height above the floor."""
        g = self.wheel_ground()
        z = {side: (g[side][0] + g[side][1]) / 2 + self.lacmap.h(self.pct[side])
             for side in SIDES}
        z["left"] += self.left_offset
        roll = math.degrees(math.atan((z["left"] - z["right"]) / self.lacmap.roll_lever))
        wb = (self.geom.wheelbase(self.pct["left"]) + self.geom.wheelbase(self.pct["right"])) / 2
        rise = (g["left"][0] + g["right"][0] - g["left"][1] - g["right"][1]) / 2
        pitch_up = math.degrees(math.atan(rise / wb))
        height = ((z["left"] + z["right"]) / 2 + self.sensor_above_legs
                  + self.geom.sensor_ahead * math.sin(math.radians(pitch_up)))
        return {"roll_deg": roll, "pitch_up_deg": pitch_up, "height": height,
                "side_z": z, "wheel_ground": g}

    def clearance(self) -> dict:
        """Smallest gap (m) over the body's length between the belly and the
        floor between the wheels, between the top and any overhang, and
        between the car's sides and anything standing beside them (inf if
        none).  Negative is a collision.  Ignores pitch."""
        g, z = self.geom, self.pose()["side_z"]
        line = (z["left"] + z["right"]) / 2 + self.sensor_above_legs
        along = np.linspace(-g.body_rear, g.body_front, 40)
        a, b = np.meshgrid(along, np.linspace(-g.centre_half_y, g.centre_half_y, 9))
        belly = line - g.belly_below_sensor - float(np.max(self.world(*self._w(a, b))))
        a, b = np.meshgrid(along, np.linspace(-g.body_width / 2, g.body_width / 2, 7))
        x, y = self._w(a, b)
        top = min((zb - line - g.top_above_sensor
                   for x0, x1, zb, _zt, y0, y1 in map(_box, self.overhead)
                   if np.any((x > x0) & (x < x1) & (y > y0) & (y < y1))),
                  default=math.inf)
        # Beside the body: anything taller than the legs can ride over, outside
        # the clutter band and over the length the wheels reach.
        reach = max(g.body_front, g.body_rear, self._wheelbase() / 2)
        a, b = np.meshgrid(np.linspace(-reach, reach, 40), np.linspace(-0.3, 0.3, 61))
        tall = (self.world(*self._w(a, b)) > 0.07) & (np.abs(b) > g.centre_half_y)
        side = (float(np.min(np.abs(b[tall]))) - g.body_width / 2) if tall.any() else math.inf
        return {"belly": belly, "top": top, "side": side}

    def cloud(self, rng, n=15000, noise_m=0.003, x=(0.15, 1.2), y=(-0.5, 0.5)):
        """The sensor-frame cloud the camera would see now: the floor sampled
        over ``x`` ahead of and ``y`` beside the sensor, and overhangs on their
        front face and underside, kept inside the field of view (no
        occlusion).  Floor under a ``mirror`` patch gives ghost returns
        below it instead (see :func:`~tof_utils.synth.sensor_cloud`)."""
        from .synth import sensor_cloud
        pose = self.pose()
        a0 = self.geom.sensor_ahead
        extra = []
        for x0, x1, zb, zt, y0, y1 in map(_box, self.overhead):
            m = max(1, n // 10)
            face = np.column_stack([np.full(m, x0), rng.uniform(y0, y1, m),
                                    rng.uniform(zb, zt, m)])
            under = np.column_stack([rng.uniform(x0, x1, m), rng.uniform(y0, y1, m),
                                     np.full(m, zb)])
            extra += [face, under]
        for x0, x1, y0, y1, zt in self.posts:
            m = max(1, n // 40)
            for fx in (x0, x1):
                extra.append(np.column_stack([np.full(m, fx), rng.uniform(y0, y1, m),
                                              rng.uniform(0.0, zt, m)]))
            for fy in (y0, y1):
                extra.append(np.column_stack([rng.uniform(x0, x1, m), np.full(m, fy),
                                              rng.uniform(0.0, zt, m)]))
        if extra:
            e = np.vstack(extra)
            ca, cb = self._car(e[:, 0], e[:, 1])
            extra = np.column_stack([ca - a0, cb, e[:, 2]])
        else:
            extra = None
        mirror = None
        if self.mirror:
            def mirror(gx, gy):
                wx, wy = self._w(a0 + gx, gy)
                on = np.zeros(np.shape(wx), bool)
                for x0, x1, y0, y1 in self.mirror:
                    on |= (wx > x0) & (wx < x1) & (wy > y0) & (wy < y1)
                return on & (np.abs(self.world(wx, wy)) < 1e-3)   # not what stands on it
        cloud = sensor_cloud(lambda gx, gy: self.world(*self._w(a0 + gx, gy)),
                             height=pose["height"],
                             pitch=math.radians(self.sensor_pitch_deg - pose["pitch_up_deg"]),
                             roll=math.radians(pose["roll_deg"]),
                             yaw=math.radians(self.geom.camera_yaw_deg),
                             x=x, y=y, n=n, noise_m=noise_m, rng=rng, extra=extra,
                             mirror=mirror)
        half = math.radians(self.fov_deg / 2)
        seen = ((cloud[:, 2] > 0) & (np.abs(np.arctan2(cloud[:, 0], cloud[:, 2])) < half)
                & (np.abs(np.arctan2(cloud[:, 1], cloud[:, 2])) < half))
        return cloud[seen]
