"""Suspension leveling policy.

Terrain is ramps, not steps, so the policy is entirely continuous.

The chassis rides at a *reference* height/attitude that is a slowly varying
estimate of the ground -- low-passed over **distance travelled**, not time, so
it is speed-independent:

  * a short bump or hump barely moves the reference, so its full height shows
    up as a per-wheel residual and the actuator absorbs it -- the chassis
    stays level;

  * a sustained grade gradually tilts the reference, so the chassis pitches
    into a long ramp instead of running the front actuators to their stops.

Each actuator target is ``gain * (ground_under_wheel - reference_at_wheel)``,
with a small deadband for sensor noise and a clamp to travel.  Targets are
computed for where each wheel *will be* after ``lookahead_s`` at the current
speed, because the sensor has already mapped that ground.

:class:`Leveler` holds the reference state; :func:`fit_ride_plane` and the
one-shot :func:`plan_suspension` are kept for tests and quick experiments.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .terrain import RobotGeometry, TerrainMap


@dataclass
class LevelingParams:
    lookahead_s: float = 0.4        # command the ground the wheel reaches in this long
    gain: float = 1.0             # fraction of the residual bump taken out
    deadband_m: float = 0.002     # ignore residuals smaller than this
    follow_grade: bool = True     # let the chassis pitch with a sustained grade
    offset_length_m: float = 1.5  # distance constant for the ride-height low-pass
    grade_length_m: float = 4.0   # distance constant for the pitch low-pass
    max_follow_slope: float = 0.20  # rise/run past which the grade is NOT followed


def fit_ride_plane(points):
    """Least-squares ``z = a + b*p + c*y`` through ``[(p, y, z), ...]``.

    3+ points -> full plane, 2 -> line in p, 1 -> level, 0 -> zero.  Returns
    ``f(p, y) -> z``.  Used by tests and :func:`plan_suspension`.
    """
    pts = [q for q in points if q is not None and not math.isnan(q[2])]
    if not pts:
        return lambda p, y: 0.0
    P = np.array(pts, dtype=float)
    if len(pts) >= 3:
        A = np.column_stack([np.ones(len(P)), P[:, 0], P[:, 1]])
        a, b, c = np.linalg.lstsq(A, P[:, 2], rcond=None)[0]
    elif len(pts) == 2:
        (p0, _, z0), (p1, _, z1) = pts
        b = (z1 - z0) / (p1 - p0) if p1 != p0 else 0.0
        a, c = z0 - b * p0, 0.0
    else:
        a, b, c = pts[0][2], 0.0, 0.0
    return lambda p, y: a + b * p + c * y


def _contacts(terrain, geom, s, v, lookahead_s):
    reach = max(0.0, v) * lookahead_s
    out = {}
    for w, p_now in geom.wheel_contacts(s).items():
        p = p_now + reach
        out[w] = (p, geom.path_y[w[1]], terrain.height(w[1], p))
    return out


class Leveler:
    """Stateful leveling controller.  Call :meth:`update` once per loop."""

    def __init__(self, geom: RobotGeometry, params: LevelingParams | None = None):
        self.geom = geom
        self.p = params or LevelingParams()
        self._ref_z = None          # smoothed ride height (m)
        self._ref_slope = 0.0       # smoothed along-track grade (rise/run)
        self._last_s = None

    def update(self, terrain: TerrainMap, s: float, v: float):
        """Return ``(targets, debug)``.

        ``targets``: ``{(axle, side): metres from mid-travel, or None}``.
        ``debug``:   per-wheel ``dict(p, z, ref, resid, slope)`` plus
                     ``_ref_z`` / ``_ref_slope``.
        """
        con = _contacts(terrain, self.geom, s, v, self.p.lookahead_s)
        zs = {w: z for w, (_, _, z) in con.items() if not math.isnan(z)}
        p_mid = float(np.mean([p for p, _, _ in con.values()]))

        # instantaneous ground estimate under the chassis
        if zs:
            mean_z = float(np.mean(list(zs.values())))
            front = [zs[w] for w in zs if w[0] == "front"]
            rear = [zs[w] for w in zs if w[0] == "rear"]
            inst_slope = ((np.mean(front) - np.mean(rear)) / self.geom.wheelbase
                          if front and rear else self._ref_slope)
        else:
            mean_z = self._ref_z if self._ref_z is not None else 0.0
            inst_slope = self._ref_slope

        # low-pass toward it, paced by distance travelled
        ds = 0.0 if self._last_s is None else max(0.0, s - self._last_s)
        self._last_s = s
        if self._ref_z is None:
            self._ref_z = mean_z
        else:
            self._ref_z += (1 - math.exp(-ds / self.p.offset_length_m)) * (mean_z - self._ref_z)
        if self.p.follow_grade and abs(inst_slope) <= self.p.max_follow_slope:
            self._ref_slope += (1 - math.exp(-ds / self.p.grade_length_m)) * (inst_slope - self._ref_slope)
        elif not self.p.follow_grade:
            self._ref_slope = 0.0

        targets, debug = {}, {"_ref_z": self._ref_z, "_ref_slope": self._ref_slope}
        for w, (p, y, z) in con.items():
            slope = terrain.slope(w[1], p)
            if math.isnan(z):
                targets[w] = None
                debug[w] = dict(p=p, z=float("nan"), ref=float("nan"),
                                resid=float("nan"), slope=slope)
                continue
            ref = self._ref_z + self._ref_slope * (p - p_mid)
            resid = z - ref
            if abs(resid) < self.p.deadband_m:
                resid = 0.0
            targets[w] = float(np.clip(self.p.gain * resid, -0.5, 0.5))
            debug[w] = dict(p=p, z=z, ref=ref, resid=resid, slope=slope)
        return targets, debug


def plan_suspension(terrain, geom, s, v, params: LevelingParams | None = None):
    """Stateless one-shot: fit a plane through the current contacts and take
    out the residual.  Fine for a single frame / a test; the loop should use
    :class:`Leveler`, which low-passes the reference over distance."""
    params = params or LevelingParams()
    con = _contacts(terrain, geom, s, v, params.lookahead_s)
    plane = (fit_ride_plane(con.values()) if params.follow_grade
             else (lambda p, y: 0.0))
    targets, debug = {}, {}
    for w, (p, y, z) in con.items():
        slope = terrain.slope(w[1], p)
        if math.isnan(z):
            targets[w] = None
            debug[w] = dict(p=p, z=float("nan"), ref=float("nan"),
                            resid=float("nan"), slope=slope)
            continue
        ref = plane(p, y)
        resid = z - ref
        if abs(resid) < params.deadband_m:
            resid = 0.0
        targets[w] = float(np.clip(params.gain * resid, -0.5, 0.5))
        debug[w] = dict(p=p, z=z, ref=ref, resid=resid, slope=slope)
    return targets, debug


def obstacle_under(debug, *, axles=("front", "rear"), threshold=0.02):
    """Wheels whose residual bump exceeds ``threshold`` -- an obstacle right
    under them that the suspension is actively working."""
    hit = []
    for w, d in debug.items():
        if isinstance(w, tuple) and w[0] in axles:
            r = d.get("resid", float("nan"))
            if not math.isnan(r) and abs(r) > threshold:
                hit.append((w[0], w[1], r))
    return hit
