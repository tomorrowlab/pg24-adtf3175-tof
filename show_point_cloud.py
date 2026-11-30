#!/usr/bin/env python3
#
# BSD 3-Clause License
#
# Copyright (c) 2019, Analog Devices, Inc.
# All rights reserved.
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
# 1. Redistributions of source code must retain the above copyright notice, this
#    list of conditions and the following disclaimer.
#
# 2. Redistributions in binary form must reproduce the above copyright notice,
#    this list of conditions and the following disclaimer in the documentation
#    and/or other materials provided with the distribution.
#
# 3. Neither the name of the copyright holder nor the names of its
#    contributors may be used to endorse or promote products derived from
#    this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
# DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
# FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
# DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
# SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
# CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
# OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
# OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
#
"""Live point cloud viewer for ADI ToF cameras, built on pyqtgraph + PyQt6.

Replaces the deprecated Open3D example, which cannot run on Python 3.13+
(Open3D ships no wheels past cp312).

Threading note: aditofpython does NOT release the GIL inside requestFrame().
Measured on an ADSD3500 over the network, a background acquisition thread drops
another thread's Python throughput from ~19,500 to ~44 iterations/sec -- a 444x
collapse that starves the Qt event loop and freezes the UI after the first
frame. So acquisition deliberately runs on the main thread under a QTimer,
whose interval leaves the event loop room to breathe between grabs. Do not
"optimise" this into a worker thread.

Usage:
    python show_point_cloud.py --ip 192.168.56.1
    python show_point_cloud.py --ip 192.168.56.1 --camera-fps 10
    python show_point_cloud.py                       # USB / local camera
"""

import aditofpython as tof
import argparse
import os
import sys
import time
from pathlib import Path
import numpy as np

import pyqtgraph as pg
from PyQt6 import QtCore, QtWidgets

# Bound by _select_gl_platform() once Qt has picked its windowing backend.
gl = None

# The ADSD3500 stores frame metadata in the first 128 bytes of the AB plane.
AB_METADATA_BYTES = 128

# A grab faster than this came out of the receive queue rather than off the
# wire. Comfortably below one frame period (~22 ms at the sensor's full rate).
BUFFERED_GRAB_SECONDS = 0.005

# When the sensor rate is known, wake this fraction of a frame period early, so
# most of the wait happens in the Qt event loop instead of inside requestFrame.
POLL_MARGIN = 0.1

# Consecutive failed grabs before giving up rather than retrying.
MAX_CONSECUTIVE_MISSES = 10


def _select_gl_platform(app) -> None:
    """Point PyOpenGL at the same windowing backend Qt actually chose.

    PyOpenGL guesses from XDG_SESSION_TYPE, which is not reliable -- it reads
    "wayland" on this machine even though the session is X11 and there is no
    wayland socket. It then loads its EGL backend while Qt renders through
    GLX, so eglGetCurrentContext() sees nothing and every
    glVertexAttribPointer() raises "Attempt to retrieve context when no valid
    context" from inside paint, before the draw call -- which is what the
    "Error while drawing item <GLScatterPlotItem...>" lines are. Qt has
    resolved its platform by the time the QApplication exists, so ask it.
    """
    if os.environ.get("PYOPENGL_PLATFORM"):
        return  # deliberately overridden; leave it alone
    name = app.platformName()
    if name.startswith("wayland") or "egl" in os.environ.get(
        "QT_XCB_GL_INTEGRATION", ""
    ):
        backend = "egl"
    elif name == "xcb":
        backend = "glx"
    else:
        # "offscreen" (headless runs over ssh) and anything unforeseen. The
        # offscreen plugin still backs onto X11 when a display exists and
        # falls back to surfaceless EGL when it does not, so follow DISPLAY.
        backend = "glx" if os.environ.get("DISPLAY") else "egl"
    os.environ["PYOPENGL_PLATFORM"] = backend

    global gl
    import pyqtgraph.opengl

    gl = pyqtgraph.opengl


def _ok(status) -> bool:
    """Did an SDK call succeed?

    Necessary because pybind11 enums define no __bool__, so *every* Status --
    GenericError included -- is truthy. `if not status:` silently never fires,
    which is why the error handling in the stock ADI examples does nothing.
    """
    return status == tof.Status.Ok


def _plane(frame, name: str) -> np.ndarray:
    """Return frame plane `name`. The buffer aliases SDK memory, so copy it."""
    return np.asarray(frame.getData(name)).copy()


class Camera:
    """Thin wrapper that opens a camera and yields frames."""

    def __init__(self, ip: str, mode: int, fps: int = 0):
        self._system = tof.System()  # kept alive for the session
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

        # setMode() applies the per-mode ini defaults, fps among them
        # (camera_itof.cpp: setAdsd3500IniParams), so ours has to come after.
        # This reaches the ADSD3500 itself -- V4L2 S_PARM plus host command
        # 0x22 -- so the sensor captures more slowly and correspondingly less
        # goes over the link. It is not a host-side throttle.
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
        """Return (depth, ab, xyz) or None if the request failed."""
        if not _ok(self.camera.requestFrame(self._frame)):
            return None
        depth = _plane(self._frame, "depth")
        ab = _plane(self._frame, "ab")
        # XYZ is signed millimetres delivered in a uint16 buffer;
        # view() reinterprets in place rather than casting.
        xyz = _plane(self._frame, "xyz").view(np.int16)
        return depth, ab, xyz

    def close(self):
        if getattr(self, "_started", False):
            self.camera.stop()
            self._started = False


class Viewer(QtWidgets.QMainWindow):
    def __init__(self, camera: Camera, args):
        super().__init__()
        self.camera = camera
        self.args = args
        self.setWindowTitle("ADI ToF — point cloud")
        self.resize(1500, 850)

        self._recentre = True
        self._frames = 0
        self._stale = 0
        self._misses = 0
        self._ab_levels = None
        # Normalised once; doing this per frame costs more than the lookup.
        self._lut = (pg.colormap.get("viridis").getLookupTable(nPts=256, alpha=False)
                     / 255.0).astype(np.float32)

        splitter = QtWidgets.QSplitter(QtCore.Qt.Orientation.Horizontal)
        self.setCentralWidget(splitter)

        # --- 3D point cloud -------------------------------------------------
        self.glview = gl.GLViewWidget()
        self.glview.setCameraPosition(distance=4.0, elevation=-10, azimuth=90)
        grid = gl.GLGridItem()
        grid.setSize(10, 10)
        grid.setSpacing(0.5, 0.5)
        self.glview.addItem(grid)
        self.scatter = gl.GLScatterPlotItem(pos=np.zeros((1, 3)), size=args.point_size)
        self.scatter.setGLOptions("opaque")
        self.glview.addItem(self.scatter)
        splitter.addWidget(self.glview)

        # --- 2D planes ------------------------------------------------------
        panel = QtWidgets.QWidget()
        layout = QtWidgets.QVBoxLayout(panel)
        layout.setContentsMargins(0, 0, 0, 0)
        self.depth_widget, self.depth_item = self._make_image_view("Depth (mm)")
        self.ab_widget, self.ab_item = self._make_image_view("Active Brightness")
        layout.addWidget(self.depth_widget)
        layout.addWidget(self.ab_widget)
        splitter.addWidget(panel)
        splitter.setSizes([1000, 500])

        self.status = self.statusBar()

        # Main-thread acquisition; see the module docstring on why not a thread.
        # requestFrame() blocks until a frame is ready and holds the GIL while
        # it does, so whatever is left of each frame period is all the event
        # loop gets. At the sensor's native rate there is nothing to leave --
        # a grab costs most of a period either way -- but once the sensor is
        # slowed down (--camera-fps 10) blocking 100 ms out of every 100 ms
        # would make the UI unusable, so we sleep until the next frame is
        # nearly due and block only for the remainder.
        #
        # Single-shot, re-armed from the end of the grab: a repeating QTimer
        # measures its interval from the previous *expiry*, so a tick that
        # overruns leaves no gap at all -- it just fires again immediately.
        # That is exactly what happens here, because a grab is about as long
        # as a frame period. Measured at 10 fps: a repeating timer left the
        # event loop 10% of wall time, re-arming from completion gives ~90%.
        #
        # None of this is the throttling that backfires. Capping the *render*
        # rate below the sensor rate leaves surplus frames to rot in the SDK's
        # ZMQ receive queue and you watch an ever-older backlog; here we
        # consume at exactly the rate the sensor produces.
        #
        # Only when --camera-fps asked for it, though. Sleeping to a schedule
        # assumes the sensor is what limits us, and at the mode's native rate
        # it is not -- the link is. The sensor reports 40 fps there but frames
        # land every ~33 ms, so pacing to 25 ms wakes at the wrong phase and
        # throughput fell from 40 to 18 fps when measured. Asking for a low
        # rate is what makes the sensor the bottleneck again.
        self._period = (1.0 / camera.fps
                        if args.camera_fps > 0 and camera.fps > 0 else 0.0)
        self._next_due = 0.0
        self.timer = QtCore.QTimer(self)
        self.timer.setSingleShot(True)
        self.timer.timeout.connect(self.tick)
        self.timer.start(0)

    def _make_image_view(self, title: str):
        widget = pg.GraphicsLayoutWidget()
        plot = widget.addPlot(title=title)
        plot.setAspectLocked(True)
        plot.hideAxis("left")
        plot.hideAxis("bottom")
        plot.invertY(True)
        item = pg.ImageItem(axisOrder="row-major")
        plot.addItem(item)
        return widget, item

    def tick(self):
        # Our cycle is slightly slower than the camera's frame period, so the
        # SDK's receive queue (ZMQ_RCVHWM, network.h: 10 frames) saturates and
        # we would render an ever-staler backlog. Drain it: a queued frame
        # returns almost instantly, whereas one still on the wire costs a full
        # frame period. The first slow grab means we have caught up, and that
        # frame is the newest -- so this costs nothing extra.
        stale = 0
        planes = None
        while True:
            started = time.perf_counter()
            nxt = self.camera.grab()
            elapsed = time.perf_counter() - started
            if nxt is None:
                break
            if planes is not None:
                stale += 1
            planes = nxt
            if elapsed > BUFFERED_GRAB_SECONDS:
                break

        if planes is None:
            # These were invisible until _ok() started catching them, so treat
            # one as a hiccup rather than tearing the viewer down.
            self._misses += 1
            self.status.showMessage(f"requestFrame() failed ({self._misses})")
            if self._misses >= MAX_CONSECUTIVE_MISSES:
                self.timer.stop()
                return
            self._next_due = time.perf_counter() + self._period
            self._rearm()
            return
        self._misses = 0
        # The drain loop returns as the frame lands, so this dates it.
        self._next_due = time.perf_counter() + self._period
        self._rearm()

        depth, ab, xyz = planes
        args = self.args

        # The metadata block would otherwise render as a bright streak.
        ab.reshape(-1)[: AB_METADATA_BYTES // ab.itemsize] = 0

        # Levels are fixed after the first frame; rescanning every frame for
        # autoLevels is a measurable cost at full rate.
        if self._ab_levels is None:
            self._ab_levels = (0, max(1, int(ab.max())))
        self.depth_item.setImage(depth, autoLevels=False, levels=(0, args.max_range))
        self.ab_item.setImage(ab, autoLevels=False, levels=self._ab_levels)

        points = xyz.reshape(-1, 3)
        depth_flat = depth.reshape(-1)
        if args.stride > 1:
            points = points[:: args.stride]
            depth_flat = depth_flat[:: args.stride]

        # depth == 0 marks pixels the depth-compute stage rejected.
        valid = depth_flat > 0
        if args.max_range:
            valid &= depth_flat <= args.max_range
        points = points[valid]
        depth_flat = depth_flat[valid]

        if points.size == 0:
            self.status.showMessage("no valid points in frame")
            return

        # mm -> m, and flip Y/Z so +Y is up and the scene faces the viewer.
        pos = points.astype(np.float32) / 1000.0
        pos[:, 1] *= -1.0
        pos[:, 2] *= -1.0

        idx = np.minimum(depth_flat // (max(args.max_range, 1) // 255 + 1), 255).astype(np.uint8)
        colors = np.empty((idx.size, 4), dtype=np.float32)
        colors[:, :3] = self._lut[idx]
        colors[:, 3] = 1.0

        self.scatter.setData(pos=pos, color=colors, size=args.point_size)
        if self._recentre:
            self.glview.opts["center"] = pg.Vector(*pos.mean(axis=0))
            self._recentre = False

        self._frames += 1
        self._stale += stale
        self.status.showMessage(
            f"frame {self._frames}   points {pos.shape[0]:,} / {depth.size:,}"
            f"   range {depth_flat.min()}–{depth_flat.max()} mm"
            f"   stale dropped {self._stale}"
            f"{f'   sensor {self.camera.fps} fps' if self.camera.fps else ''}"
        )

    def _rearm(self):
        """Schedule the next grab, timed from now rather than the last expiry."""
        if self.args.fps > 0:
            self.timer.start(max(1, round(1000 / self.args.fps)))
        elif self._period:
            wait = self._next_due - POLL_MARGIN * self._period - time.perf_counter()
            self.timer.start(max(0, round(wait * 1000)))
        else:
            self.timer.start(0)

    def keyPressEvent(self, event):
        if event.key() == QtCore.Qt.Key.Key_C:
            self._recentre = True
        elif event.key() in (QtCore.Qt.Key.Key_Q, QtCore.Qt.Key.Key_Escape):
            self.close()
        else:
            super().keyPressEvent(event)

    def closeEvent(self, event):
        self.timer.stop()
        self.camera.close()
        super().closeEvent(event)


def main() -> int:
    parser = argparse.ArgumentParser(description="Live ADI ToF point cloud viewer")
    parser.add_argument("--ip", default="", help="camera IP, e.g. 192.168.56.1 (omit for USB)")
    parser.add_argument("--mode", type=int, default=2, help="camera mode (default: 2)")
    parser.add_argument("--stride", type=int, default=1, help="keep every Nth point")
    parser.add_argument("--point-size", type=float, default=2.0, help="rendered point size")
    parser.add_argument("--camera-fps", type=int, default=0,
                        help="set the sensor's own capture rate, e.g. 10, which "
                             "cuts link bandwidth; 0 (default) keeps the "
                             "mode's configured rate")
    parser.add_argument("--fps", type=float, default=0.0,
                        help="cap refresh rate; 0 (default) paces off the "
                             "camera. Capping below the sensor rate adds "
                             "display latency -- lower --camera-fps instead")
    parser.add_argument("--max-range", type=int, default=4096,
                        help="depth clamp in mm, used for colouring and filtering")
    args = parser.parse_args()

    app = QtWidgets.QApplication(sys.argv)
    _select_gl_platform(app)
    # antialias costs more than it buys on a dense scatter at full frame rate.
    pg.setConfigOptions(antialias=False, imageAxisOrder="row-major")
    try:
        camera = Camera(args.ip, args.mode, args.camera_fps)
    except Exception as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1
    viewer = Viewer(camera, args)
    viewer.show()
    rc = app.exec()
    # Tear down in this order: stop the timer, then the stream, so the SDK's
    # async receive thread is idle before anything is collected.
    viewer.timer.stop()
    camera.close()

    # Even after a clean stop, the SDK's ZMQ context teardown races its receive
    # thread during C++ static destruction and intermittently aborts with
    # "Context was terminated" -- after all our work is done and the camera is
    # stopped. Exiting here skips those destructors so the process reports the
    # real status instead of dumping core. The OS reclaims the sockets.
    sys.stdout.flush()
    sys.stderr.flush()
    os._exit(rc)


if __name__ == "__main__":
    raise SystemExit(main())
