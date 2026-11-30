"""Ground-plane calibration: fit a flat surface, derive the sensor->ground
rigid transform, persist it.

Ground frame:  origin on the ground directly beneath the sensor,
               +X forward (optical axis projected onto the ground),
               +Y left, +Z up.  The calibrated flat surface is Z = 0.

Roll, pitch and sensor height come out of the plane fit.  Yaw is not
observable from a flat surface, so "forward" is *defined* as the optical axis
projected down onto the ground.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

# Unit vectors for the forward-axis choice, in the sensor optical frame
# (X right, Y down, Z forward -- see CLAUDE.md).
AXES = {
    "x": (1.0, 0.0, 0.0), "-x": (-1.0, 0.0, 0.0),
    "y": (0.0, 1.0, 0.0), "-y": (0.0, -1.0, 0.0),
    "z": (0.0, 0.0, 1.0), "-z": (0.0, 0.0, -1.0),
}


def fit_plane(pts, thresh=0.012, iters=300, rng=None):
    """RANSAC plane fit.  Returns ``(normal, offset, info)``.

    Plane is ``normal . x + offset = 0``, with ``normal`` oriented so the
    sensor (the coordinate origin) is on the +normal side -- i.e. ``normal``
    points up and ``offset`` is the sensor's height above the surface.
    """
    rng = rng or np.random.default_rng(0)
    n = len(pts)
    if n < 500:
        raise RuntimeError(
            f"only {n} points in view -- need a fuller look at the flat surface")

    sample = pts[rng.choice(n, size=min(n, 20000), replace=False)]

    best_count, best_model = 0, None
    for _ in range(iters):
        tri = pts[rng.choice(n, size=3, replace=False)]
        nrm = np.cross(tri[1] - tri[0], tri[2] - tri[0])
        ln = np.linalg.norm(nrm)
        if ln < 1e-9:
            continue
        nrm /= ln
        off = -nrm @ tri[0]
        count = int(np.count_nonzero(np.abs(sample @ nrm + off) < thresh))
        if count > best_count:
            best_count, best_model = count, (nrm, off)
    if best_model is None:
        raise RuntimeError("plane fit failed -- point cloud is degenerate")

    # Least-squares refit on the full-cloud inliers of the best RANSAC model.
    nrm, off = best_model
    inliers = pts[np.abs(pts @ nrm + off) < thresh]
    centroid = inliers.mean(axis=0)
    _u, _s, vt = np.linalg.svd(inliers - centroid, full_matrices=False)
    nrm = vt[-1] / np.linalg.norm(vt[-1])
    off = float(-nrm @ centroid)

    if off < 0:                                         # orient normal toward sensor
        nrm, off = -nrm, -off

    resid = inliers @ nrm + off
    info = {
        "rms_mm": float(np.sqrt(np.mean(resid ** 2)) * 1000.0),
        "inlier_frac": len(inliers) / n,
        "n_points": int(n),
    }
    return nrm, off, info


def build_transform(normal, offset, forward_axis="z"):
    """Rigid transform sensor -> ground frame.  Returns ``(R, t, diagnostics)``.

        p_ground = R @ p_sensor + t

    R's rows are the ground-frame basis vectors (forward, left, up) written in
    sensor coordinates.  t lifts the surface to Z = 0.
    """
    up = normal / np.linalg.norm(normal)

    f_raw = np.array(AXES[forward_axis], dtype=float)
    proj = f_raw - (f_raw @ up) * up
    if np.linalg.norm(proj) < 0.20:                     # ~11 deg of vertical
        raise RuntimeError(
            f"the sensor's '{forward_axis}' axis is nearly vertical, so a flat "
            "surface can't define 'forward'.  Mount the camera looking more "
            "level, or pick a different forward_axis.")
    fwd = proj / np.linalg.norm(proj)
    left = np.cross(up, fwd)
    left /= np.linalg.norm(left)
    fwd = np.cross(left, up)                            # re-orthogonalise

    R = np.stack([fwd, left, up])
    h = float(offset)
    t = np.array([0.0, 0.0, h])

    optical_g = R @ f_raw
    # The sensor's lateral axis, turned to point right the same way `left`
    # is built (up x fwd), so roll agrees with the map's left and right
    # whichever way the sensor's +X points.  On the car it points left: with
    # +X taken as right, the right side up read as right side down
    # (2026-11-02), and lac_sweep put LAC 1 on the wrong side.
    lateral = np.array([1.0, 0.0, 0.0])
    if lateral @ np.cross(f_raw, up) < 0:
        lateral = -lateral
    right_g = R @ lateral
    diag = {
        "height_m": h,
        "pitch_deg": float(np.degrees(np.arcsin(
            np.clip(-optical_g[2] / np.linalg.norm(optical_g), -1, 1)))),
        # positive roll == right side down (viewed from behind the sensor)
        "roll_deg": float(np.degrees(np.arcsin(np.clip(-right_g[2], -1, 1)))),
    }
    return R, t, diag


def transform(pts, R, t):
    """Apply ``p_ground = R @ p_sensor + t`` to an (N, 3) array."""
    return pts @ R.T + t


def _fmt_age(seconds: float) -> str:
    if seconds < 90:
        return f"{seconds:.0f}s ago"
    if seconds < 5400:
        return f"{seconds / 60:.0f} min ago"
    if seconds < 172800:
        return f"{seconds / 3600:.1f} h ago"
    return f"{seconds / 86400:.1f} days ago"


@dataclass
class GroundFrame:
    """The sensor->ground transform plus the fit diagnostics."""

    R: np.ndarray
    t: np.ndarray
    meta: dict = field(default_factory=dict)

    # --- use --------------------------------------------------------------- #
    def to_ground(self, pts_sensor) -> np.ndarray:
        """(N, 3) sensor-frame points (metres) -> ground frame."""
        return transform(np.asarray(pts_sensor), self.R, self.t)

    @property
    def height(self) -> float:
        return float(self.meta.get("height_m", self.t[2]))

    @property
    def pitch_deg(self) -> float:
        return float(self.meta.get("pitch_deg", float("nan")))

    @property
    def roll_deg(self) -> float:
        return float(self.meta.get("roll_deg", float("nan")))

    def yawed(self, deg: float) -> "GroundFrame":
        """The same floor with X turned so that a camera mounted ``deg`` to the
        left of the direction of travel (negative: to the right) has X along
        the travel.  Idempotent: ``meta["yaw_deg"]`` records what's applied."""
        a = math.radians(deg - float(self.meta.get("yaw_deg", 0.0)))
        if a == 0.0:
            return self
        c, s = math.cos(a), math.sin(a)
        Rz = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
        return GroundFrame(R=Rz @ self.R, t=Rz @ self.t, meta={**self.meta, "yaw_deg": deg})

    @property
    def age(self) -> str:
        if "created" not in self.meta:
            return "unknown"
        return _fmt_age(time.time() - self.meta["created"])

    # --- construction ---------------------------------------------------------- #
    @classmethod
    def fit(cls, cloud_sensor, *, forward_axis="z", thresh=0.012, iters=300,
            rng=None, extra_meta=None) -> "GroundFrame":
        normal, offset, info = fit_plane(cloud_sensor, thresh, iters, rng)
        R, t, diag = build_transform(normal, offset, forward_axis)
        meta = {**diag, **info, "forward_axis": forward_axis,
                "created": time.time()}
        if extra_meta:
            meta.update(extra_meta)
        return cls(R=R, t=t, meta=meta)

    # --- persistence ----------------------------------------------------------- #
    def save(self, path) -> None:
        scalars = {k: v for k, v in self.meta.items()
                   if isinstance(v, (int, float, str))}
        np.savez(path, R=self.R, t=self.t, **scalars)

    @classmethod
    def load(cls, path) -> "GroundFrame":
        path = Path(path)
        if not path.exists():
            raise FileNotFoundError(
                f"{path.name} not found -- run a calibration first")
        z = np.load(path, allow_pickle=False)
        meta = {k: (z[k].item() if z[k].ndim == 0 else z[k])
                for k in z.files if k not in ("R", "t")}
        return cls(R=z["R"], t=z["t"], meta=meta)
