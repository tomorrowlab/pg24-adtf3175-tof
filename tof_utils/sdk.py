"""Thin wrapper over the ADI ToF Python binding.

Everything that touches `aditofpython` directly lives here.  See CLAUDE.md for
the SDK gotchas this papers over -- truthy Status enums, aliased buffers, the
signed-XYZ-in-uint16 trap.
"""

import numpy as np

import aditofpython as tof


def _ok(status) -> bool:
    """Did an SDK call succeed?

    pybind11 enums define no __bool__, so *every* Status is truthy --
    `if not status:` never fires.  Always compare explicitly.
    """
    return status == tof.Status.Ok


def _plane(frame, name: str) -> np.ndarray:
    """Return frame plane `name`.  The buffer aliases SDK memory, so copy it."""
    return np.asarray(frame.getData(name)).copy()


class Camera:
    """Opens a camera and yields frames.

    Args:
        ip: camera host for the ``ip:`` URI, or "" for USB / on-target.
        mode: sensor mode (2 == 512x512 depth+ab+xyz).
        fps: sensor capture rate; 0 keeps the mode default.
    """

    def __init__(self, ip: str, mode: int, fps: int = 0):
        self._system = tof.System()  # kept alive for the session -- see CLAUDE.md
        cameras = []
        uri = f"ip:{ip}" if ip else ""
        status = self._system.getCameraList(cameras, uri)
        if not cameras:
            raise RuntimeError(f"no cameras found (getCameraList -> {status})")

        self.camera = cameras[0]
        if not _ok(self.camera.initialize()):
            raise RuntimeError("camera.initialize() failed")

        modes = []
        self.camera.getAvailableModes(modes)
        if mode not in modes:
            raise RuntimeError(f"mode {mode} unavailable; camera offers {modes}")
        if not _ok(self.camera.setMode(mode)):
            raise RuntimeError(f"camera.setMode({mode}) failed")

        # setMode() applies the per-mode ini defaults, fps among them, so ours
        # has to come after.  This reaches the ADSD3500 itself (V4L2 S_PARM plus
        # host command 0x22) -- the sensor captures more slowly and less crosses
        # the link.  It is not a host-side throttle.
        self.fps = 0
        if fps > 0:
            if not _ok(self.camera.adsd3500SetFrameRate(fps)):
                raise RuntimeError(f"adsd3500SetFrameRate({fps}) failed")
        status, self.fps = self.camera.adsd3500GetFrameRate()
        if not _ok(status):
            self.fps = fps  # read-back unsupported; trust what we asked for

        details = tof.CameraDetails()
        self.camera.getDetails(details)
        self.intrinsics = details.intrinsics

        if not _ok(self.camera.start()):
            raise RuntimeError("camera.start() failed")
        self._frame = tof.Frame()
        self._started = True

    def grab(self):
        """Return (depth, ab, xyz) or None if the request failed.

        depth: (H, W) uint16 mm.  ab: (H, W) uint16.  xyz: (H, W, 3) int16 mm.
        """
        if not _ok(self.camera.requestFrame(self._frame)):
            return None
        depth = _plane(self._frame, "depth")
        ab = _plane(self._frame, "ab")
        # XYZ is signed mm delivered in a uint16 buffer; view() reinterprets in
        # place rather than casting.
        xyz = _plane(self._frame, "xyz").view(np.int16)
        return depth, ab, xyz

    def close(self):
        if getattr(self, "_started", False):
            self.camera.stop()
            self._started = False
