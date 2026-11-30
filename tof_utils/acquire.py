"""Point-cloud acquisition, isolated in a child process.

The SDK never runs in the parent.  Two reasons, both in CLAUDE.md:

  * ``requestFrame()`` holds the GIL, so acquisition sharing a process with a
    UI or a control loop starves it (~444x slowdown measured).
  * the SDK's ZMQ teardown races its receive thread and intermittently
    SIGABRTs / segfaults on exit.

So a child (``python -m tof_utils.acquire``) talks to the camera and streams
framed metric clouds over its stdout; the parent holds an :class:`Acq` and
reads :meth:`Acq.cloud`.  A crashed child is just an EOF the parent recovers
from with :func:`acquire`.
"""

from __future__ import annotations

import os
import subprocess
import sys
import time
from dataclasses import dataclass
from pathlib import Path

import numpy as np

# Wire framing: magic, then uint64 point count, then count*3 little-endian
# float32 (metres, sensor frame); with ``AcqConfig.with_ab``, _MAGIC_AB and
# count*4: each point's active brightness after its xyz.
_MAGIC = b"CLD1"
_MAGIC_AB = b"CLD2"

_PKG_DIR = Path(__file__).resolve().parent.parent


@dataclass(frozen=True)
class AcqConfig:
    ip: str = "aditof"
    mode: int = 2
    fps: int = 10
    frames: int = 5          # frames merged into one streamed cloud
    max_range: float = 4.0   # metres; drop farther returns before any transform
    min_ab: int = 0          # drop pixels dimmer than this active brightness; 0 keeps all
    with_ab: bool = False    # also stream each point's active brightness (Acq.ab)
    verbose: bool = False    # let the child's SDK chatter through to stderr


# --------------------------------------------------------------------------- #
# Shared frame handling (runs in the child)                                   #
# --------------------------------------------------------------------------- #

def _grab_newest(cam):
    """Drain the SDK receive queue and return the freshest (depth, ab, xyz).

    A queued frame returns in well under 5 ms; one still on the wire costs a
    full frame period.  The first slow grab is therefore the fresh one.
    """
    newest = None
    for _ in range(20):
        t = time.perf_counter()
        g = cam.grab()
        if g is None:
            break
        newest = g
        if time.perf_counter() - t > 0.005:
            break
    return newest


def capture_cloud(cam, frames: int, max_range_m: float, min_ab: int = 0,
                  with_ab: bool = False) -> np.ndarray:
    """Accumulate valid points from `frames` fresh frames.  Returns (N, 3) m,
    or (N, 4) with each point's active brightness after its xyz if `with_ab`.

    `min_ab` drops pixels with less active brightness than that.  Pixels
    that see a near edge against something far or faint (into an opening,
    past a roof edge) report about the edge's distance at their own angle:
    false points, but almost no light comes back with them (ab 3-10, against
    ~20-400 off real surfaces, measured 2026-10-30)."""
    acc = []
    attempts = 0
    while len(acc) < frames and attempts < frames * 5 + 20:
        attempts += 1
        g = _grab_newest(cam)
        if g is None:
            time.sleep(0.05)
            continue
        depth, ab, xyz = g
        pts = xyz.reshape(-1, 3).astype(np.float32) / 1000.0
        d = depth.reshape(-1)
        m = d > 0                                       # 0 == rejected pixel
        if max_range_m:
            m &= d <= int(max_range_m * 1000)
        if min_ab:
            m &= ab.reshape(-1) >= min_ab               # the header row reads bright; harmless
        m &= np.abs(pts).sum(axis=1) > 0                # guard all-zero XYZ
        if with_ab:
            pts = np.column_stack([pts, ab.reshape(-1).astype(np.float32)])
        acc.append(pts[m])
    if not acc:
        raise RuntimeError("captured no frames -- is the camera reachable?")
    return np.concatenate(acc, axis=0)


# --------------------------------------------------------------------------- #
# Parent-side handle                                                          #
# --------------------------------------------------------------------------- #

class Acq:
    """A running acquisition child.  Call :meth:`cloud` for each frame."""

    def __init__(self, cfg: AcqConfig):
        argv = [sys.executable, "-m", "tof_utils.acquire",
                "--ip", cfg.ip, "--mode", str(cfg.mode), "--fps", str(cfg.fps),
                "--frames", str(cfg.frames), "--max-range", str(cfg.max_range),
                "--min-ab", str(cfg.min_ab)] + (["--with-ab"] if cfg.with_ab else [])
        self.ab = None
        self._proc = subprocess.Popen(
            argv, cwd=str(_PKG_DIR), stdout=subprocess.PIPE,
            stderr=None if cfg.verbose else subprocess.DEVNULL)

    def _read_exactly(self, n: int) -> bytes:
        chunks, got = [], 0
        while got < n:
            b = self._proc.stdout.read(n - got)
            if not b:
                raise RuntimeError(
                    "acquisition subprocess ended early -- camera unreachable "
                    "or the SDK crashed (set AcqConfig.verbose to see why)")
            chunks.append(b)
            got += len(b)
        return b"".join(chunks)

    def cloud(self) -> np.ndarray:
        """Block for the next (N, 3) float32 cloud in the sensor frame, metres.
        With ``AcqConfig.with_ab``, :attr:`ab` is then its points' active
        brightness."""
        magic = self._read_exactly(4)
        if magic not in (_MAGIC, _MAGIC_AB):
            raise RuntimeError("acquisition stream out of sync")
        n = int.from_bytes(self._read_exactly(8), "little")
        if magic == _MAGIC:
            self.ab = None
            return np.frombuffer(self._read_exactly(12 * n), "<f4").reshape(n, 3)
        a = np.frombuffer(self._read_exactly(16 * n), "<f4").reshape(n, 4)
        self.ab = a[:, 3].copy()
        return np.ascontiguousarray(a[:, :3])

    def close(self):
        self._proc.terminate()
        try:
            self._proc.wait(timeout=2)
        except subprocess.TimeoutExpired:
            self._proc.kill()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()


def acquire(cfg: AcqConfig, label: str = "capture", tries: int = 3):
    """Start acquisition, returning ``(first_cloud, Acq)``.

    Retries a child that dies before its first frame -- the SDK intermittently
    throws "Context was terminated" on connect and a fresh process usually
    succeeds.
    """
    last = None
    for attempt in range(1, tries + 1):
        acq = Acq(cfg)
        try:
            return acq.cloud(), acq
        except RuntimeError as exc:
            last = exc
            acq.close()
            if attempt < tries:
                print(f"  {label}: attempt {attempt} failed, retrying ...",
                      file=sys.stderr)
                time.sleep(1.0)
    raise RuntimeError(f"{label} failed after {tries} attempts: {last}")


# --------------------------------------------------------------------------- #
# Child entry point: python -m tof_utils.acquire                              #
# --------------------------------------------------------------------------- #

def _child_main() -> None:
    import argparse

    ap = argparse.ArgumentParser(description="ToF acquisition child -- not for direct use")
    ap.add_argument("--ip", default="aditof")
    ap.add_argument("--mode", type=int, default=2)
    ap.add_argument("--fps", type=int, default=10)
    ap.add_argument("--frames", type=int, default=5)
    ap.add_argument("--max-range", type=float, default=4.0)
    ap.add_argument("--min-ab", type=int, default=0)
    ap.add_argument("--with-ab", action="store_true")
    a = ap.parse_args()

    # The SDK's network layer writes chatter ("Conn established") straight to
    # fd 1, which would corrupt the frame stream.  Keep the real stdout as a
    # private handle and point fd 1 at stderr for everyone else.
    wire = os.fdopen(os.dup(1), "wb", buffering=0)
    os.dup2(2, 1)

    from tof_utils.sdk import Camera

    cam = None
    for attempt in range(1, 5):
        try:
            cam = Camera(a.ip, a.mode, a.fps)
            break
        except Exception as exc:                        # Unreachable, "Context ..."
            print(f"acq: connect attempt {attempt} failed: {exc}", file=sys.stderr)
            time.sleep(1.5)
    if cam is None:
        os._exit(3)

    try:
        while True:
            pts = capture_cloud(cam, a.frames, a.max_range, a.min_ab, a.with_ab).astype("<f4")
            wire.write(_MAGIC_AB if a.with_ab else _MAGIC)
            wire.write(len(pts).to_bytes(8, "little"))
            wire.write(pts.tobytes())
    except (BrokenPipeError, OSError):
        pass                                           # parent went away
    except Exception as exc:
        print(f"acq: {exc}", file=sys.stderr)
        os._exit(4)
    os._exit(0)


if __name__ == "__main__":
    _child_main()
