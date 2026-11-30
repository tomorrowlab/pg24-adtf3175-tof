"""Find the nearest obstacle in view and turn the car to line up on it.  DRAFT.

The maps in :mod:`tof_utils.terrain` are indexed by distance along a
straight path, so steering happens first, parked: look, turn on the spot,
look again, until driving straight would take the target where it's
wanted -- between the wheels (``"centre"``, to go over or under it) or under
one side's wheels (``"left"`` / ``"right"``, a ramp to level over).  The
camera closes the loop: the rear wheels are fixed and skid in a turn, so
the car only roughly turns the commanded angle, about a point that isn't
known exactly.

Driving straight keeps a target's left-right offset, so "lined up" is just
the target's offset from the centre line being within a tolerance of the
aim, however far away it is.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

AIMS = ("centre", "left", "right")


@dataclass
class Target:
    """An obstacle in the ground frame (X ahead of the sensor, Y left, Z up)."""

    x_near: float      # nearest point seen
    x_far: float       # farthest point seen (its back may be hidden)
    y: float           # middle of its left-right extent, + = left
    width: float
    height: float      # top above the floor
    n: int             # points


def aim_offset(aim: str, track: float) -> float:
    """Where the target should pass, left of the centre line (m)."""
    return {"centre": 0.0, "left": track / 2, "right": -track / 2}[aim]


def find_target(pts_g, *, x_range=(0.25, 2.5), y_half=1.0, min_height=0.02,
                max_height=0.6, cell=0.04, min_pts=4, min_cells=3):
    """The nearest cluster of points standing on or hanging over the floor,
    or None.  ``pts_g``: ground-frame points with the floor at z = 0.

    Points between ``min_height`` and ``max_height`` are binned on a
    ``cell`` grid; cells with ``min_pts`` or more are joined to their
    neighbours (diagonals too), and the cluster of at least ``min_cells``
    cells that reaches nearest the car wins."""
    p = np.asarray(pts_g)
    p = p[(p[:, 0] > x_range[0]) & (p[:, 0] < x_range[1]) & (np.abs(p[:, 1]) < y_half)
          & (p[:, 2] > min_height) & (p[:, 2] < max_height)]
    if len(p) == 0:
        return None
    ix = ((p[:, 0] - x_range[0]) / cell).astype(int)
    iy = ((p[:, 1] + y_half) / cell).astype(int)
    counts = np.zeros((ix.max() + 1, iy.max() + 1), int)
    np.add.at(counts, (ix, iy), 1)
    label = _components(counts >= min_pts)
    best = None
    for k in range(1, label.max() + 1):
        cells = np.argwhere(label == k)
        if len(cells) >= min_cells and (best is None or cells[:, 0].min() < best[0]):
            best = (cells[:, 0].min(), k)
    if best is None:
        return None
    q = p[label[ix, iy] == best[1]]
    x_lo, x_hi = np.percentile(q[:, 0], [2, 98])
    y_lo, y_hi = np.percentile(q[:, 1], [2, 98])
    return Target(x_near=float(x_lo), x_far=float(x_hi), y=float((y_lo + y_hi) / 2),
                  width=float(y_hi - y_lo), height=float(np.percentile(q[:, 2], 98)),
                  n=len(q))


def _components(occ):
    """8-connected labels (1, 2, ...) of the True cells of ``occ``; 0 elsewhere."""
    label = np.zeros(occ.shape, int)
    n = 0
    for start in zip(*np.nonzero(occ)):
        if label[start]:
            continue
        n += 1
        label[start] = n
        stack = [start]
        while stack:
            i, j = stack.pop()
            for a in (i - 1, i, i + 1):
                for b in (j - 1, j, j + 1):
                    if (0 <= a < occ.shape[0] and 0 <= b < occ.shape[1]
                            and occ[a, b] and not label[a, b]):
                        label[a, b] = n
                        stack.append((a, b))
    return label


def target_line(pts_g, target: Target, *, min_height=0.02, x_bin=0.04, min_pts=20, full=0.8):
    """The target's middle line, ``(a, b)`` with ``y = a + b * x``, from the
    middle of its left-right extent in each ``x_bin`` -- skipping bins where
    less than ``full`` of its width shows (the far end of a ramp seen only
    by one edge would skew the angle) -- or ``None`` if under two bins
    qualify.  To follow along a ramp
    rather than just reach it."""
    p = np.asarray(pts_g)
    p = p[(p[:, 0] >= target.x_near) & (p[:, 0] <= target.x_far) & (p[:, 2] > min_height)
          & (np.abs(p[:, 1] - target.y) < target.width)]
    xs, ys = [], []
    for x0 in np.arange(target.x_near, target.x_far, x_bin):
        s = p[(p[:, 0] >= x0) & (p[:, 0] < x0 + x_bin), 1]
        if len(s) >= min_pts:
            lo, hi = np.percentile(s, [2, 98])
            if hi - lo > full * target.width:
                xs.append(x0 + x_bin / 2)
                ys.append((lo + hi) / 2)
    if len(xs) < 2:
        return None
    b, a = np.polyfit(xs, ys, 1)
    return float(a), float(b)


def turn_for(target: Target, y_aim: float, pivot_x: float) -> float:
    """Heading change (rad, + = left) that, turning about a point on the
    centre line ``pivot_x`` ahead of the sensor, puts the target's near edge
    ``y_aim`` left of the centre line."""
    dx = target.x_near - pivot_x
    r = math.hypot(dx, target.y)
    return math.atan2(target.y, dx) - math.asin(max(-1.0, min(1.0, y_aim / r)))


def aim(look, spin, y_aim: float, pivot_x: float, *, tol=0.015, max_turns=6, log=print):
    """Turn until the target ``look()`` returns is within ``tol`` (m) of
    ``y_aim``.  ``look()`` -> :class:`Target` or None; ``spin(rad)`` turns the
    car about that much on the spot (+ = left).  Returns (target, lined_up).

    Each turn's result rescales the next: if a turn took out only 70 % of
    the error, the next asks for 1/0.7 of the angle."""
    gain = 1.0
    t = look()
    for i in range(max_turns + 1):
        if t is None:
            log("aim: nothing in view to aim at")
            return None, False
        err = t.y - y_aim
        log(f"aim: target {t.x_near:.2f}-{t.x_far:.2f} m ahead, {t.y * 1000:+.0f} mm left, "
            f"{t.width * 1000:.0f} mm wide, {t.height * 1000:.0f} mm tall; "
            f"{err * 1000:+.0f} mm off")
        if i > 0 and abs(prev) > 3 * tol:
            done = (prev - err) / prev            # fraction of the error the turn took out
            if done > 0.1:
                gain = min(3.0, max(0.5, gain / done))
        if abs(err) <= tol:
            return t, True
        if i == max_turns:
            break
        dpsi = turn_for(t, y_aim, pivot_x) * gain
        log(f"aim: turning {math.degrees(dpsi):+.1f} deg")
        spin(dpsi)
        prev = err
        t = look()
    log(f"aim: not lined up after {max_turns} turns")
    return t, False
