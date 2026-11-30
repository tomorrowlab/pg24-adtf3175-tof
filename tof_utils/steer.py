"""Steering while driving: keep to the middle of a passage.  DRAFT.

The car doesn't hold its heading -- the rear wheels are fixed, so it
skid-steers, and it creeps a degree or two every 20 cm -- and the camera
can't see the heading directly.  What it can see is what stands either side
of the path ahead: posts, walls, the legs of a table.  Each update takes the
middle of the free gap between the nearest of those on each side, at a
range of distances ahead, fits a line through the middles, and steers for
the point on it ``lookahead`` ahead of the axle midpoint (pure pursuit).

The camera loses the posts once they're ~0.25 m ahead of it, while the rear
wheels are still ~0.3 m behind it, so the last stretch through is driven
blind.  The creep is steady, though, so the steering learns it: ``bias``
integrates the pursuit's correction over distance (``ki`` per metre) while a
passage or target is in view, and is what's left steering when none is.
The legs steer too -- when the sides differ, both axles skew -- and the
caller passes the opposite of that turn as ``feedforward``.  With no
passage in view and no ``fallback`` point (a seek target) that bias is the
whole command.

Small heading changes leave :class:`~tof_utils.terrain.TerrainMap` and
:class:`~tof_utils.terrain.ClearanceMap` usable: they're indexed by distance
travelled, and the car only weaves by centimetres.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


def passage_middle(pts_g, *, inner, reach=0.5, max_gap=0.6, x_range=(0.25, 1.0), x_bin=0.05,
                   min_h=0.06, max_h=0.20, min_pts=10):
    """``(x, y)`` rows (m, ground frame: X ahead of the sensor, Y left): per
    ``x_bin`` with something standing on both sides -- ``min_h``-``max_h``
    above the floor, further out than ``inner`` (closer in is clutter to ride
    over), nearer than ``reach`` -- the middle between the nearest on each
    side.  Gaps wider than ``max_gap`` aren't a passage to keep to."""
    p = np.asarray(pts_g)
    p = p[(p[:, 2] > min_h) & (p[:, 2] < max_h) & (p[:, 0] > x_range[0]) & (p[:, 0] < x_range[1])
          & (np.abs(p[:, 1]) > inner) & (np.abs(p[:, 1]) < reach)]
    out = []
    for x0 in np.arange(x_range[0], x_range[1], x_bin):
        s = p[(p[:, 0] >= x0) & (p[:, 0] < x0 + x_bin)]
        left, right = s[s[:, 1] > 0, 1], s[s[:, 1] < 0, 1]
        if len(left) >= min_pts and len(right) >= min_pts:
            lo, hi = np.percentile(right, 98), np.percentile(left, 2)
            if hi - lo < max_gap:
                out.append((x0 + x_bin / 2, (lo + hi) / 2))
    return np.array(out).reshape(-1, 2)


@dataclass
class Steerer:
    """Pure-pursuit steering for the middle of a passage, plus a learned
    ``bias`` for the car's creep.  ``curvature`` (1/m, + = left) is
    low-passed by ``smooth`` per update; :meth:`speeds` turns it into wheel
    speeds over an effective ``track`` (larger than the real one if the car
    turns less than asked)."""

    track: float
    sensor_ahead: float
    inner: float                    # nearer the centre line than this is clutter, not a wall
    lookahead: float = 0.3          # m ahead of the axle midpoint to steer for
    max_curvature: float = 1.0      # 1/m (2.0 over-steered on the car, 2026-10-30)
    smooth: float = 0.3
    ki: float = 5.0                 # per metre: how fast the bias takes up the creep
    max_bias: float = 0.5           # 1/m
    curvature: float = 0.0
    bias: float = 0.0
    source: str = ""                # what it steered for last: "passage", "target" or ""
    target: tuple | None = None     # ...and where, (x, y) m from the sensor

    def update(self, pts_g, fallback=None, ds: float = 0.0, feedforward: float = 0.0) -> float:
        """Steer for the passage in ``pts_g`` (ground frame), else for
        ``fallback`` (x, y) in the same frame, else by the bias alone.
        ``ds``: distance driven since the last update (m), for the bias.
        ``feedforward`` (1/m) is added as is: the opposite of the turn the
        legs put in (CarGeometry.leg_curvature)."""
        mid = passage_middle(pts_g, inner=self.inner)
        x_look = self.lookahead - self.sensor_ahead            # in the sensor's frame
        target = None
        if len(mid) >= 2:
            b, a = np.polyfit(mid[:, 0], mid[:, 1], 1)
            target, self.source = (x_look, a + b * x_look), "passage"
        elif len(mid) == 1:
            target, self.source = (x_look, mid[0, 1]), "passage"
        elif fallback is not None:
            target, self.source = fallback, "target"
        else:
            self.source = ""
        self.target = target
        k = 0.0
        if target is not None:
            x, y = target[0] + self.sensor_ahead, target[1]    # from the axle midpoint
            k = 2 * y / (x * x + y * y)
            self.bias = float(np.clip(self.bias + self.ki * k * ds, -self.max_bias, self.max_bias))
        k = float(np.clip(k + self.bias + feedforward, -self.max_curvature, self.max_curvature))
        self.curvature += self.smooth * (k - self.curvature)
        return self.curvature

    def speeds(self, v: float) -> dict:
        """Wheel speeds by side for ``v`` along the axle middle."""
        dv = v * self.curvature * self.track / 2
        return {"left": v - dv, "right": v + dv}
