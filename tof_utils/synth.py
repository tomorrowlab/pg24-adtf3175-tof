"""Synthetic sensor clouds, for tests and hardware-free dry runs.

Given a ground-height function ``z = f(x, y)`` in the ground frame and a sensor
pose, produce the (N, 3) sensor-frame point cloud that sensor would report.
"""

from __future__ import annotations

import numpy as np


def _rot(axis, ang):
    c, s = np.cos(ang), np.sin(ang)
    x, y, z = axis
    return np.array([
        [c + x * x * (1 - c), x * y * (1 - c) - z * s, x * z * (1 - c) + y * s],
        [y * x * (1 - c) + z * s, c + y * y * (1 - c), y * z * (1 - c) - x * s],
        [z * x * (1 - c) - y * s, z * y * (1 - c) + x * s, c + z * z * (1 - c)],
    ])


def sensor_cloud(ground_fn, *, height, pitch=0.0, roll=0.0, yaw=0.0,
                 x=(0.15, 3.2), y=(-0.7, 0.7), n=60000, noise_m=0.003, rng=None,
                 extra=None, mirror=None, ghost_frac=0.5, ghost_depth=(0.01, 0.6)):
    """Sample ``ground_fn(x, y)`` and express the points in the sensor frame.

    Ground frame: X fwd, Y left, Z up.  A level sensor has optical axis +X,
    right -Y, down -Z; apply yaw about +Z, pitch about +Y (nose down), roll
    about the optical axis.  Angles in radians.  ``extra``: (M, 3) more
    ground-frame points (e.g. on an overhang), appended after the ground's.

    ``mirror(x, y)``: True where the ground is a mirror.  It returns nothing
    itself; ``ghost_frac`` of the rays that hit it come back from whatever
    they bounce onto, and so read as a point further along the same ray,
    ``ghost_depth`` (m) below the floor.
    """
    rng = rng or np.random.default_rng(0)
    S0 = np.column_stack([(0.0, -1.0, 0.0), (0.0, 0.0, -1.0), (1.0, 0.0, 0.0)])
    M = _rot((0, 0, 1), yaw) @ _rot((0, 1, 0), pitch) @ _rot((1, 0, 0), roll)
    R_sg = M @ S0                          # sensor basis -> ground coords
    sensor_pos = np.array([0.0, 0.0, height])

    xs = rng.uniform(x[0], x[1], n)
    ys = rng.uniform(y[0], y[1], n)
    p_ground = np.column_stack([xs, ys, ground_fn(xs, ys)])
    if mirror is not None:
        on = mirror(xs, ys)
        ghost = on & (rng.random(n) < ghost_frac)
        d = rng.uniform(*ghost_depth, int(ghost.sum()))
        ray = p_ground[ghost] - sensor_pos
        p_ground[ghost] = sensor_pos + ray * (1 + d / -ray[:, 2])[:, None]
        p_ground = p_ground[~on | ghost]
    if extra is not None:
        p_ground = np.vstack([p_ground, extra])
    p_sensor = (p_ground - sensor_pos) @ R_sg          # R_sg^T @ v == v @ R_sg
    p_sensor += rng.normal(0.0, noise_m, p_sensor.shape)
    return p_sensor.astype(np.float32)


def ramp_world(*, grade=0.06, start=0.6, crest=1.4, height=0.05):
    """A gentle up-ramp: flat, then a linear rise to ``height`` between
    ``start`` and ``crest``, then flat again.  Not a step."""
    def f(x, y):
        z = np.clip((x - start) / (crest - start), 0.0, 1.0) * height
        return z * np.ones_like(y)
    f.grade = grade
    return f
