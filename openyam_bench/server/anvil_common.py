"""Pieces both real-robot backends share: the latest-frame camera cache and the freshness report.

Cameras on the real bench arrive as JPEGs on a network thread (rosbridge ``CompressedImage`` on the legacy stack,
binary frames of ``WS /api/v1/cameras/stream`` on anvil-web). :class:`CameraCache` keeps only the newest JPEG per
camera, stamped with this host's ``time.monotonic()`` at receipt (Linux ``CLOCK_MONOTONIC``, so another process on
the same machine can compare it with its own clock) and a sequence number. Decoding happens on a decoder thread per
camera, only while someone has asked for that camera recently, so the control thread never decodes and never waits:
:meth:`CameraCache.frame` returns the newest decoded frame or raises at once.

Nothing here limits, clamps or gates motion (CONTRACT: no limits in the server).
"""

from __future__ import annotations

import io
import threading
import time
from dataclasses import dataclass

import numpy as np

from ..description import CameraDescription
from ..geometry import Pose
from ..types import CameraFrame

__all__ = ["CameraCache", "NoFrame", "decode_jpeg_size"]

# How long a camera stays decoded after the last frame() call for it.
DEMAND_S = 2.0


class NoFrame(TimeoutError):
    """No frame has arrived (yet) for a camera; raised at once, never after a wait."""


def decode_jpeg_size(jpeg: bytes) -> tuple[int, int] | None:
    """``(width, height)`` from a JPEG's SOF header, or None. Reads markers only (no pixel decode)."""
    b = memoryview(jpeg)
    if len(b) < 4 or b[0] != 0xFF or b[1] != 0xD8:
        return None
    i = 2
    n = len(b)
    while i + 9 < n:
        if b[i] != 0xFF:
            i += 1
            continue
        marker = b[i + 1]
        if marker in (0xD8, 0x01) or 0xD0 <= marker <= 0xD7:
            i += 2
            continue
        seg = (b[i + 2] << 8) | b[i + 3]
        if marker in (0xC0, 0xC1, 0xC2, 0xC3, 0xC5, 0xC6, 0xC7, 0xC9, 0xCA, 0xCB, 0xCD, 0xCE, 0xCF):
            h = (b[i + 5] << 8) | b[i + 6]
            w = (b[i + 7] << 8) | b[i + 8]
            return (w, h) if w and h else None
        i += 2 + seg
    return None


@dataclass
class _Slot:
    t: float = 0.0  # time.monotonic() at receipt
    seq: int = 0  # frames received since start (local count)
    remote_seq: int | None = None  # the sender's own sequence, when it has one
    jpeg: bytes = b""
    size: tuple[int, int] | None = None  # from the JPEG header at receipt
    error: str | None = None  # why the camera is not delivering (as the vendor says), cleared by the next frame
    decoded_seq: int = 0
    rgb: np.ndarray | None = None
    decoded_t: float = 0.0
    wanted_until: float = 0.0
    decode_error: str | None = None


class CameraCache:
    """Newest JPEG per camera + demand-driven background decode. Thread-safe."""

    def __init__(self, names: list[str], decode_size: dict[str, tuple[int, int]] | None = None):
        self._lock = threading.Lock()
        self._cond = threading.Condition(self._lock)
        self._slots = {n: _Slot() for n in names}
        self._size = dict(decode_size or {})
        self._closed = False
        self._gen = 0  # bumped by reset(): a decode started before it is dropped
        self._threads: list[threading.Thread] = []

    # ------------------------------------------------------------------ lifecycle
    def start(self) -> None:
        for n in self._slots:
            th = threading.Thread(target=self._decoder, args=(n,), daemon=True, name=f"openyam-anvil-decode-{n}")
            th.start()
            self._threads.append(th)

    def close(self) -> None:
        with self._cond:
            self._closed = True
            self._cond.notify_all()
        for th in self._threads:
            th.join(2)

    # ------------------------------------------------------------------ producer side (network thread)
    def put(self, name: str, jpeg: bytes, remote_seq: int | None = None) -> None:
        size = decode_jpeg_size(jpeg)
        with self._cond:
            s = self._slots.get(name)
            if s is None:
                return
            s.t = time.monotonic()
            s.seq += 1
            s.remote_seq = remote_seq
            s.jpeg = bytes(jpeg)
            s.size = size
            s.error = None
            self._cond.notify_all()

    def set_error(self, name: str, error: str | None) -> None:
        with self._lock:
            if name in self._slots:
                self._slots[name].error = error

    def reset(self) -> None:
        """Forget every frame (after a reconnect): nothing older than the new connection is served."""
        with self._lock:
            self._gen += 1
            for n in self._slots:
                self._slots[n] = _Slot(wanted_until=self._slots[n].wanted_until)

    # ------------------------------------------------------------------ consumer side
    def latest_jpeg(self, name: str) -> tuple[float, int, bytes] | None:
        """``(t_monotonic, seq, jpeg)`` of the newest frame, or None. Never decodes, never waits."""
        with self._lock:
            s = self._slots.get(name)
            if s is None or not s.jpeg:
                return None
            return s.t, s.seq, s.jpeg

    def frame(self, cd: CameraDescription, source: str) -> CameraFrame:
        """Newest decoded frame of camera ``cd``; never waits for the network. While the camera is watched (called
        within the last ``DEMAND_S``) its decoder thread keeps the decoded frame current; the first call after a
        pause decodes the newest JPEG inline once. Raises :class:`NoFrame` while no frame has arrived. ``t`` is the
        receipt time of the JPEG the pixels came from."""
        now = time.monotonic()
        with self._cond:
            s = self._slots.get(cd.name)
            if s is None:
                raise KeyError(cd.name)
            first = s.wanted_until < now
            s.wanted_until = now + DEMAND_S
            if first:
                self._cond.notify_all()
            inline = bool(s.jpeg) and (s.rgb is None or (first and s.decoded_seq != s.seq))
            jpeg, seq, jt, gen = s.jpeg, s.seq, s.t, self._gen
        if inline:
            self._decode_into(cd.name, jpeg, seq, jt, gen)
        with self._lock:
            s = self._slots[cd.name]
            rgb, t, err, derr, have = s.rgb, s.decoded_t, s.error, s.decode_error, bool(s.jpeg)
        if rgb is None:
            if err:
                raise NoFrame(f"camera {cd.name} ({source}): {err}")
            if derr:
                raise NoFrame(f"camera {cd.name} ({source}): cannot decode its JPEG: {derr}")
            raise NoFrame(f"camera {cd.name} ({source}): {'decoding the first frame' if have else 'no frame received yet'}")
        h, w = rgb.shape[:2]
        K = cd.intrinsics.copy()
        K[0] *= w / cd.width  # the bench may stream another resolution than described
        K[1] *= h / cd.height
        return CameraFrame(name=cd.name, t=t, rgb=rgb, depth=None, K=K, pose=Pose.identity())

    def freshness(self, now: float | None = None) -> dict[str, dict]:
        now = time.monotonic() if now is None else now
        with self._lock:
            return {
                n: {
                    "age_s": (now - s.t) if s.jpeg else None,
                    "seq": s.seq,
                    "remote_seq": s.remote_seq,
                    "size": s.size,
                    "error": s.error or s.decode_error,
                }
                for n, s in self._slots.items()
            }

    # ------------------------------------------------------------------ decoder thread
    def _decode_into(self, name: str, jpeg: bytes, seq: int, t: float, gen: int) -> None:
        from PIL import Image

        try:
            im = Image.open(io.BytesIO(jpeg))
            size = self._size.get(name)
            if size is not None and im.format == "JPEG":
                im.draft("RGB", size)  # DCT-domain downscale, never below the described size
            rgb = np.asarray(im.convert("RGB"))
            err = None
        except Exception as e:  # noqa: BLE001
            rgb, err = None, f"{type(e).__name__}: {e}"
        with self._lock:
            s = self._slots[name]
            if gen != self._gen or seq < s.decoded_seq:  # reset() since, or a newer frame already decoded
                return
            s.decoded_seq = seq
            s.decode_error = err
            if rgb is not None:
                s.rgb, s.decoded_t = rgb, t

    def _decoder(self, name: str) -> None:
        while True:
            with self._cond:
                while not self._closed:
                    s = self._slots[name]
                    if s.jpeg and s.seq != s.decoded_seq and s.wanted_until >= time.monotonic():
                        break
                    self._cond.wait(0.5)
                if self._closed:
                    return
                s = self._slots[name]
                jpeg, seq, t, gen = s.jpeg, s.seq, s.t, self._gen
            self._decode_into(name, jpeg, seq, t, gen)
