"""Client of the Praxis-1 bridge server (``tools/praxis/praxis_bridge.py``, protocol ``praxis-bridge/1``)."""

from __future__ import annotations

import io
import json
import os
import time
import urllib.request

import msgpack
import numpy as np

DEFAULT_URL = os.environ.get("PRAXIS_URL", "ws://127.0.0.1:8001/ws")


def nd(a: np.ndarray) -> dict:
    a = np.ascontiguousarray(a)
    return {"nd": str(a.dtype), "shape": list(a.shape), "data": a.tobytes()}


def from_nd(d) -> np.ndarray:
    if isinstance(d, dict) and "nd" in d:
        return np.frombuffer(d["data"], dtype=np.dtype(d["nd"])).reshape(d["shape"])
    return np.asarray(d)


def jpeg(img: np.ndarray, quality: int = 92) -> bytes:
    from PIL import Image

    buf = io.BytesIO()
    Image.fromarray(np.ascontiguousarray(img)).save(buf, format="JPEG", quality=quality)
    return buf.getvalue()


def unjpeg(b: bytes) -> np.ndarray:
    from PIL import Image

    return np.asarray(Image.open(io.BytesIO(b)).convert("RGB"))


class PraxisClient:
    """One WebSocket to the bridge; one Praxis session (robot episode) at a time.

    >>> c = PraxisClient("ws://praxis-serve:8001/ws")
    >>> c.open("Pick up the white cup, then place it on the tray", seed=0)
    >>> r = c.step(obs)   # obs in the praxis bimanual format (see praxis_bridge.py)
    >>> r["left"].shape   # (21 or 24, 12): [xyz, R row-major] per row, rig frame
    """

    def __init__(self, url: str = DEFAULT_URL, *, timeout: float = 120.0, jpeg_quality: int = 92):
        from websockets.sync.client import connect

        self.url = url
        self.timeout = timeout
        self.jpeg_quality = jpeg_quality
        self._ws = connect(url, open_timeout=timeout, max_size=256 * 1024 * 1024, close_timeout=5)
        self.settings: dict = {}

    def _call(self, msg: dict) -> dict:
        self._ws.send(msgpack.packb(msg, use_bin_type=True))
        out = msgpack.unpackb(self._ws.recv(timeout=self.timeout), raw=False)
        if not out.get("ok"):
            raise RuntimeError(f"praxis bridge: {out.get('error')}")
        return out

    def health(self) -> dict:
        return self._call({"op": "health"})

    def open(self, prompt: str, *, seed: int = 0, video: bool = True, sampler: dict | None = None,
             max_context_chunks: int = 1) -> dict:
        out = self._call({"op": "open", "prompt": prompt, "seed": int(seed), "video": bool(video),
                          "sampler": sampler or {}, "max_context_chunks": int(max_context_chunks)})
        self.settings = out.get("settings", {})
        return out

    def step(self, obs: dict, *, task: str | None = None) -> dict:
        """``obs``: ``image.*`` -> (T, 260, 416, 3) uint8, ``robot_state.<s>.ee_pose`` -> (T, 7),
        ``grip.<s>`` -> (T,). Returns the decoded result: ``left``/``right`` (N, 12), ``grip`` (N, 2),
        ``t`` (N,), ``video`` (list of canvas JPEG bytes), ``timing``, ``rtt_s``."""
        wire = {}
        for k, v in obs.items():
            if k.startswith("image."):
                wire[k] = [jpeg(f, self.jpeg_quality) for f in np.asarray(v)]
            else:
                wire[k] = nd(np.asarray(v, dtype=np.float32))
        msg = {"op": "step", "obs": wire}
        if task:
            msg["task"] = task
        t0 = time.time()
        out = self._call(msg)
        out["rtt_s"] = time.time() - t0
        for k in ("left", "right", "grip", "t"):
            out[k] = from_nd(out[k]).astype(np.float64)
        return out

    def close(self) -> None:
        try:
            self._call({"op": "close"})
        except Exception:
            pass
        try:
            self._ws.close()
        except Exception:
            pass

    def __enter__(self) -> "PraxisClient":
        return self

    def __exit__(self, *exc) -> None:
        self.close()


def health(url: str = DEFAULT_URL, timeout: float = 10.0) -> dict:
    """``GET /health`` of the bridge (``ws://host:port/ws`` -> ``http://host:port/health``)."""
    http = url.replace("wss://", "https://").replace("ws://", "http://").rsplit("/ws", 1)[0] + "/health"
    with urllib.request.urlopen(http, timeout=timeout) as r:
        return json.loads(r.read())
