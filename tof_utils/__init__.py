"""Reusable pieces for the ToF-driven suspension controller.

    from tof_utils import AcqConfig, acquire, GroundFrame, RobotGeometry, TerrainMap

Submodules:
    sdk       -- the aditofpython wrapper (Camera); the only SDK-touching code
    acquire   -- point-cloud acquisition in an isolated child process
    ground    -- flat-surface calibration, sensor->ground transform (GroundFrame)
    terrain   -- robot geometry, wheel-path sampling, rolling TerrainMap,
                ClearanceMap (what the body rides over or ducks under)
    seek      -- find the nearest obstacle and turn to line up on it
    steer     -- keep to the middle of a passage while driving
    plotting  -- matplotlib rendering (import explicitly)
    synth     -- synthetic clouds for tests / dry runs
"""

from .acquire import Acq, AcqConfig, acquire, capture_cloud
from .ground import AXES, GroundFrame, build_transform, fit_plane, transform
from .terrain import (
    SIDES,
    WHEELS,
    ClearanceMap,
    RobotGeometry,
    TerrainMap,
    detect_x_span,
    wheel_profile,
    wheel_profiles,
)

__all__ = [
    "Acq", "AcqConfig", "acquire", "capture_cloud",
    "AXES", "GroundFrame", "build_transform", "fit_plane", "transform",
    "SIDES", "WHEELS", "ClearanceMap", "RobotGeometry", "TerrainMap", "detect_x_span",
    "wheel_profile", "wheel_profiles",
]
