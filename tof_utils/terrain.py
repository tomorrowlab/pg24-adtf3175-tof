"""From a ground-frame point cloud to a rolling estimate of the terrain under
each wheel.

Two coordinate ideas:

  * **ground frame** (from :class:`~tof_utils.ground.GroundFrame`): X is
    distance *ahead of the sensor*, fixed to the sensor.

  * **travel frame**: X (here called ``p``) is distance along the path the
    robot is driving, fixed to the world.  As the robot advances its odometry
    ``s`` grows; a point the sensor reports at ground-frame X ``gx`` sits at
    ``p = s + geom.sensor_ahead + gx``.

:class:`TerrainMap` accumulates observations in the travel frame so the
estimate of a patch of ground persists after it leaves the field of view and
passes under the wheels.

Everything here is deliberately *continuous* -- fine grid, EMA updates, linear
interpolation, contact-patch averaging, analytic slope.  Real terrain is
ramps, not steps, and the suspension wants smooth targets.
"""

from __future__ import annotations

from dataclasses import dataclass

import math

import numpy as np

SIDES = ("left", "right")
WHEELS = (("front", "left"), ("front", "right"),
          ("rear", "left"), ("rear", "right"))


# --------------------------------------------------------------------------- #
# Geometry                                                                    #
# --------------------------------------------------------------------------- #

@dataclass
class RobotGeometry:
    """Where the wheels and the sensor are, relative to a reference point
    midway along the wheelbase.  All metres.  PLACEHOLDER defaults."""

    track: float = 0.10          # centre-to-centre of the two wheel paths
    wheelbase: float = 0.30      # front axle to rear axle
    camera_offset: float = 0.0   # sensor left of the robot centreline (+ = left)
    sensor_ahead: float = 0.25   # sensor origin ahead of the reference point
    strip: float = 0.10          # Y width sampled around each wheel path
    tyre_width: float = 0.06     # contact-patch width, for height queries

    @property
    def path_y(self) -> dict:
        """Ground/travel-frame Y of each wheel path."""
        c = -self.camera_offset
        return {"left": c + self.track / 2.0, "right": c - self.track / 2.0}

    @property
    def axle_dx(self) -> dict:
        """Signed distance of each axle ahead of the reference point."""
        return {"front": self.wheelbase / 2.0, "rear": -self.wheelbase / 2.0}

    def wheel_contacts(self, s: float) -> dict:
        """Travel-frame position ``p`` of each wheel's contact point at
        odometry ``s``.  Keyed by ``(axle, side)``."""
        return {(axle, side): s + dx
                for axle, dx in self.axle_dx.items()
                for side in SIDES}


# --------------------------------------------------------------------------- #
# Wheel-path sampling from one cloud                                          #
# --------------------------------------------------------------------------- #

def wheel_profile(pts_g, y_center, strip, x_edges, min_pts, z_clip, max_spread=None):
    """Ground height along one wheel path from a single ground-frame cloud.

    Points more than ``z_clip`` from the calibrated plane are dropped before
    binning -- walls and stray returns are not ground.  Each X bin reports the
    median Z of its points (and a 15-85 percentile band); a bin with fewer
    than ``min_pts`` points, or whose band is wider than ``max_spread``,
    reports NaN.  Ground gives a tight band; ghosts in a mirror scatter.
    """
    in_strip = np.abs(pts_g[:, 1] - y_center) <= strip / 2.0
    in_z = np.abs(pts_g[:, 2]) <= z_clip
    band = pts_g[in_strip & in_z]
    x, z = band[:, 0], band[:, 2]

    nb = len(x_edges) - 1
    xc = 0.5 * (x_edges[:-1] + x_edges[1:])
    z_med = np.full(nb, np.nan)
    z_lo = np.full(nb, np.nan)
    z_hi = np.full(nb, np.nan)
    cnt = np.zeros(nb, dtype=int)

    bi = np.digitize(x, x_edges) - 1
    for b in range(nb):
        sel = z[bi == b]
        cnt[b] = sel.size
        if sel.size >= min_pts:
            lo, hi = np.percentile(sel, [15.0, 85.0])
            if max_spread is None or hi - lo <= max_spread:
                z_med[b] = np.median(sel)
                z_lo[b], z_hi[b] = lo, hi

    ok = np.isfinite(z_med)
    grade_deg = rough_m = np.nan
    if ok.sum() >= 2:
        coef = np.polyfit(xc[ok], z_med[ok], 1)
        grade_deg = float(np.degrees(np.arctan(coef[0])))
        rough_m = float(np.sqrt(np.mean((z_med[ok] - np.polyval(coef, xc[ok])) ** 2)))

    return {
        "y": y_center, "xc": xc, "z_med": z_med, "z_lo": z_lo, "z_hi": z_hi,
        "cnt": cnt, "raw_x": x, "raw_z": z, "n": int(band.shape[0]),
        "grade_deg": grade_deg, "rough_m": rough_m,
    }


def wheel_profiles(pts_g, geom: RobotGeometry, *, x_min, x_max, x_bin=0.05,
                   min_pts=6, z_clip=0.25, max_spread=None) -> dict:
    """{"left": profile, "right": profile} for one ground-frame cloud."""
    edges = np.arange(x_min, x_max + x_bin, x_bin)
    return {side: wheel_profile(pts_g, geom.path_y[side], geom.strip,
                                edges, min_pts, z_clip, max_spread)
            for side in SIDES}


def detect_x_span(pts_g, geom: RobotGeometry, z_clip=0.25):
    """X range over which either wheel strip actually has returns.

    Past the far end the grazing angle makes returns unusable; nearer than the
    closest strip point there is nothing to see.
    """
    keep = np.abs(pts_g[:, 2]) <= z_clip
    inb = np.zeros(len(pts_g), dtype=bool)
    for side in SIDES:
        inb |= np.abs(pts_g[:, 1] - geom.path_y[side]) <= geom.strip / 2.0
    xs = pts_g[keep & inb & (pts_g[:, 0] > 0.0), 0]
    if xs.size < 50:
        return 0.10, 1.50
    return (float(max(0.03, np.percentile(xs, 1) - 0.03)),
            float(np.percentile(xs, 99) + 0.10))


# --------------------------------------------------------------------------- #
# Rolling terrain estimate in the travel frame                               #
# --------------------------------------------------------------------------- #

class TerrainMap:
    """Continuous ground-height estimate along each wheel path.

    A fixed-pitch grid per side, filled by EMA as observations arrive and read
    back by interpolation.  The grid window slides forward with the robot
    (:meth:`recenter`) so memory stays bounded.
    """

    def __init__(self, geom: RobotGeometry, *, cell=0.02, window=8.0,
                 ema=0.35, confidence_step=0.34):
        self.geom = geom
        self.cell = float(cell)
        self._n = int(round(window / cell))
        self._p0 = 0.0                          # travel coord of grid index 0
        self._z = {s: np.full(self._n, np.nan) for s in SIDES}
        self._c = {s: np.zeros(self._n) for s in SIDES}   # 0..1 confidence
        self._ema = float(ema)
        self._cstep = float(confidence_step)

    # --- grid helpers ---------------------------------------------------------- #
    def _index(self, p):
        return np.round((np.asarray(p) - self._p0) / self.cell).astype(int)

    def _coords(self, side):
        return self._p0 + np.arange(self._n) * self.cell

    # --- ingest -------------------------------------------------------------- #
    def observe(self, s: float, profiles: dict) -> None:
        """Fold one cloud's wheel profiles into the map.

        ``profiles`` is the output of :func:`wheel_profiles`; its ``xc`` is
        ground-frame X (ahead of the sensor).  ``s`` is current odometry.
        """
        base = s + self.geom.sensor_ahead
        for side, prof in profiles.items():
            ok = np.isfinite(prof["z_med"])
            idx = self._index(base + prof["xc"][ok])
            zs = prof["z_med"][ok]
            for i, zi in zip(idx, zs):
                if not 0 <= i < self._n:
                    continue
                if np.isnan(self._z[side][i]):
                    self._z[side][i] = zi
                else:
                    self._z[side][i] += self._ema * (zi - self._z[side][i])
                self._c[side][i] = min(1.0, self._c[side][i] + self._cstep)

    # --- query ------------------------------------------------------------------ #
    def height(self, side: str, p, *, patch=None) -> float:
        """Estimated ground height at travel coord ``p`` on wheel path ``side``.

        Averages over a contact patch of width ``patch`` (default: the tyre
        width) so a point query does not chatter on noise.  Returns NaN where
        the map has no data.
        """
        patch = self.geom.tyre_width if patch is None else patch
        grid = self._coords(side)
        z = self._z[side]
        finite = np.isfinite(z)
        if finite.sum() < 2:
            return float("nan")
        lo, hi = p - patch / 2.0, p + patch / 2.0
        sel = finite & (grid >= lo) & (grid <= hi)
        if sel.any():
            return float(np.mean(z[sel]))
        return float(np.interp(p, grid[finite], z[finite],
                               left=np.nan, right=np.nan))

    def slope(self, side: str, p, *, span=0.15) -> float:
        """Local grade (rise / run, i.e. dz/dp) around ``p``.  Feed-forward for
        an approaching ramp.  NaN if unknown."""
        a = self.height(side, p - span / 2.0, patch=self.cell)
        b = self.height(side, p + span / 2.0, patch=self.cell)
        if np.isnan(a) or np.isnan(b):
            return float("nan")
        return (b - a) / span

    def confidence(self, side: str, p) -> float:
        grid = self._coords(side)
        i = int(np.clip(self._index(p), 0, self._n - 1))
        return float(self._c[side][i])

    def coverage(self, side: str, p_lo, p_hi) -> float:
        """Fraction of the [p_lo, p_hi] travel span that has an estimate."""
        grid = self._coords(side)
        m = (grid >= p_lo) & (grid <= p_hi)
        if not m.any():
            return 0.0
        return float(np.isfinite(self._z[side][m]).mean())

    # --- housekeeping ------------------------------------------------------------ #
    def recenter(self, s: float, *, keep_behind=1.0) -> None:
        """Slide the grid so it starts ``keep_behind`` m behind the reference
        point at odometry ``s``.  Cells that fall off the back are lost."""
        new_p0 = s - keep_behind
        shift = int(round((new_p0 - self._p0) / self.cell))
        if shift <= 0:
            return
        for side in SIDES:
            for arr, fill in ((self._z[side], np.nan), (self._c[side], 0.0)):
                arr[:-shift] = arr[shift:]
                arr[-shift:] = fill
        self._p0 += shift * self.cell


# --------------------------------------------------------------------------- #
# What the chassis has to clear                                               #
# --------------------------------------------------------------------------- #

class ClearanceMap:
    """Along the travel path: the top of anything standing on the floor
    between the wheel paths (to ride over), and the underside of anything
    hanging over the car's corridor (to duck under).

    Points are split by height at ``split``: below it they are floor
    clutter, above it overhang.  Nothing in between is passable either way,
    so the split only decides which limit reports it.  Each cell takes the
    ``q`` quantile from the top (floor) or bottom (overhang), and at least
    the ``k``-th point, so stray returns -- the few percent of edge pixels a
    real camera puts between an edge and what's behind it -- don't count.
    A cell is only updated where points are seen: an
    overhang that has left the top of the field of view as the car closes in
    stays mapped.  Closer than ``hold_x`` ahead of the sensor a cell is only
    seen in part (the top of a block drops out of view while the floor
    beside it is still seen), so there a view can make a cell worse -- higher
    clutter, a lower overhang -- but not better.  An overhang cell needs
    ``over_min_pts`` in one view: under a dark roof, stray light put a few
    faint points per frame at about the camera's height (2026-11-02), where a
    real overhang in view gives hundreds or thousands.
    """

    def __init__(self, *, sensor_ahead, centre_half, corridor_half, split,
                 cell=0.02, window=8.0, ema=0.5, min_pts=6, k=3, q=0.1, hold_x=0.35,
                 over_min_pts=None):
        self.sensor_ahead = float(sensor_ahead)
        self.centre_half = float(centre_half)
        self.corridor_half = float(corridor_half)
        self.split = float(split)
        self.cell = float(cell)
        self._n = int(round(window / cell))
        self._p0 = 0.0
        self._floor = np.full(self._n, np.nan)
        self._over = np.full(self._n, np.nan)
        self._ema, self._min_pts, self._k = float(ema), int(min_pts), int(k)
        self._over_min_pts = int(min_pts if over_min_pts is None else over_min_pts)
        self.q = float(q)
        self.hold_x = float(hold_x)

    def _index(self, p):
        return np.round((np.asarray(p) - self._p0) / self.cell).astype(int)

    def observe(self, s: float, pts_g) -> None:
        """Fold one ground-frame cloud in, taken at odometry ``s``."""
        pts_g = np.asarray(pts_g)
        idx = self._index(s + self.sensor_ahead + pts_g[:, 0])
        y, z = np.abs(pts_g[:, 1]), pts_g[:, 2]
        inwin = (idx >= 0) & (idx < self._n)
        low = inwin & (y < self.centre_half) & (z <= self.split)
        high = inwin & (y < self.corridor_half) & (z > self.split)
        near = pts_g[:, 0] < self.hold_x
        for part, worse_only in ((~near, False), (near, True)):
            m, n = low & part, high & part
            self._fold(self._floor, idx[m], -z[m], sign=-1.0, worse_only=worse_only)
            self._fold(self._over, idx[n], z[n], sign=1.0, worse_only=worse_only,
                       min_pts=self._over_min_pts)

    def _fold(self, grid, idx, key, sign, worse_only=False, min_pts=None):
        """Per cell, the ``q`` quantile (at least the k-th) smallest ``key``
        (``sign * key`` is the height);
        ``worse_only``: only where that's higher clutter / a lower overhang."""
        if idx.size == 0:
            return
        order = np.lexsort((key, idx))
        idx, key = idx[order], key[order]
        cells, start, count = np.unique(idx, return_index=True, return_counts=True)
        for c, i0, n in zip(cells, start, count):
            if n < (self._min_pts if min_pts is None else min_pts):
                continue
            v = sign * key[i0 + min(max(self._k, math.ceil(self.q * n)), n) - 1]
            if np.isnan(grid[c]):
                grid[c] = v
            elif not worse_only or sign * (v - grid[c]) < 0:
                grid[c] += self._ema * (v - grid[c])

    def _span(self, grid, p_lo, p_hi):
        i0 = max(0, int(np.floor((p_lo - self._p0) / self.cell + 0.5)))
        i1 = min(self._n, int(np.ceil((p_hi - self._p0) / self.cell - 0.5)) + 1)
        z = grid[i0:i1]
        return z[np.isfinite(z)]

    def floor_top(self, p_lo, p_hi) -> float:
        """Highest floor clutter between the wheel paths over [p_lo, p_hi]; NaN if unseen."""
        z = self._span(self._floor, p_lo, p_hi)
        return float(z.max()) if z.size else float("nan")

    def overhang(self, p_lo, p_hi) -> float:
        """Lowest overhang over the corridor over [p_lo, p_hi]; NaN if none seen."""
        z = self._span(self._over, p_lo, p_hi)
        return float(z.min()) if z.size else float("nan")

    def recenter(self, s: float, *, keep_behind=1.0) -> None:
        """As :meth:`TerrainMap.recenter`."""
        shift = int(round((s - keep_behind - self._p0) / self.cell))
        if shift <= 0:
            return
        for arr in (self._floor, self._over):
            arr[:-shift] = arr[shift:]
            arr[-shift:] = np.nan
        self._p0 += shift * self.cell
