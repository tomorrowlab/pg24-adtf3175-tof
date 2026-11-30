"""matplotlib rendering of wheel-path profiles.  Import only when plotting --
keeps matplotlib off the control-loop path.
"""

from __future__ import annotations

import numpy as np


def draw_profiles(axes, profiles, ground, *, x_range, z_clip, frame_info=""):
    """Draw left/right :func:`~tof_utils.terrain.wheel_profile` dicts onto a
    pair of shared axes.

    Args:
        axes: two matplotlib axes (top = left wheel, bottom = right).
        profiles: sequence of two profile dicts, each with a ``y`` key.
        ground: a :class:`~tof_utils.ground.GroundFrame` (for the title).
        x_range: (x_min, x_max) for the shared x-axis.
        z_clip: caps the y-axis; also what was used to filter the data.
    """
    titles = ("LEFT wheel path", "RIGHT wheel path")
    finite = []
    for ax, prof, name in zip(axes, profiles, titles):
        ax.clear()
        ax.axhline(0.0, color="0.6", lw=1.0, zorder=1)
        ax.scatter(prof["raw_x"], prof["raw_z"], s=3, c="tab:blue",
                   alpha=0.10, edgecolors="none", zorder=2)
        ok = np.isfinite(prof["z_med"])
        if ok.any():
            # Full arrays (NaN in empty bins) so the line and band break at
            # gaps -- an occlusion shadow must not be bridged by a ramp.
            ax.fill_between(prof["xc"], prof["z_lo"], prof["z_hi"], where=ok,
                            color="tab:orange", alpha=0.25, zorder=3,
                            label="15-85%")
            ax.plot(prof["xc"], prof["z_med"], "-o", color="tab:orange",
                    ms=4, lw=1.6, zorder=4, label="median")
            finite.append(prof["z_lo"][ok])
            finite.append(prof["z_hi"][ok])
        g, r = prof["grade_deg"], prof["rough_m"]
        stat = "no data"
        if np.isfinite(g):
            stat = f"grade {g:+.1f} deg    roughness {r * 1000:.0f} mm rms"
        ax.set_title(f"{name}   (Y = {prof['y']:+.2f} m)     [{stat}]",
                     fontsize=10, loc="left")
        ax.set_ylabel("height Z (m)")
        ax.grid(True, alpha=0.3)
        ax.legend(loc="upper right", fontsize=8, framealpha=0.9)

    axes[-1].set_xlabel("distance ahead of sensor,  X (m)")
    axes[0].set_xlim(*x_range)

    # Scale to the bulk of the data, not the tallest bin, so a single obstacle
    # near an edge does not squash the ground detail everywhere else.
    half = 0.05
    if finite:
        half = np.nanpercentile(np.abs(np.concatenate(finite)), 95) * 1.3
    half = float(np.clip(half, 0.05, z_clip))
    axes[0].set_ylim(-half, half)

    axes[0].figure.suptitle(
        f"Wheel-path ground profile      "
        f"sensor {ground.height * 1000:.0f} mm up, "
        f"pitch {ground.pitch_deg:+.1f} deg, roll {ground.roll_deg:+.1f} deg      "
        f"calib {ground.age}    {frame_info}",
        fontsize=10)
