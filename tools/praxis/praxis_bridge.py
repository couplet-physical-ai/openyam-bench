"""Praxis-1 bridge server for openyam-bench (runs on the GPU box, in the praxis venv).

Wraps ``praxis.pipeline.PraxisPipeline`` with the bimanual checkpoint ``praxis-1-yam``: one
session (one robot episode) at a time, and per call it returns the 15 Hz commands of the chunk
AND, on request, the predicted video chunk (the 3-view canvas the model imagined), which the
official Positronic server (``python -m praxis.serve``) never returns.

    python praxis_bridge.py --checkpoint checkpoints/praxis-1-yam --port 8001

HTTP ``GET /health`` -> JSON (model, GPU, busy). WebSocket ``/ws`` speaks ``praxis-bridge/1``,
msgpack maps in binary frames; arrays travel as ``{"nd": dtype, "shape": [...], "data": bytes}``,
images as lists of JPEG/PNG bytes (one per frame) or uint8 ``nd`` arrays ``(T, H, W, 3)``:

    -> {"op": "open", "prompt": str, "seed": int, "video": bool,
        "sampler": {"num_steps", "t_shift", "cfg_scale", "cfg_video_scale"} (optional),
        "max_context_chunks": 1}
    <- {"ok": true, "op": "opened", "fps": 15.0, "views": [...], "tile": [256, 416], "settings": {...}}
    -> {"op": "step", "obs": {"image.exterior": [...], "image.wrist_left": [...], "image.wrist_right": [...],
        "robot_state.left.ee_pose": nd (T, 7), "robot_state.right.ee_pose": nd (T, 7),
        "grip.left": nd (T,), "grip.right": nd (T,)}, "task": str (optional)}
    <- {"ok": true, "op": "result", "rows": N, "left": nd (N, 12) [xyz, R row-major],
        "right": nd (N, 12), "grip": nd (N, 2), "t": nd (N,), "video": [JPEG canvas frames],
        "depth": d, "seed": s, "timing": {"step_s", "video_s", "decode_obs_s"}}
    -> {"op": "close"}

T is 1 on the first call of a session and 25 (24 executed frames at 15 Hz + the current one)
afterwards, as in the praxis pipeline. Errors come back as ``{"ok": false, "error": str}``.
"""

from __future__ import annotations

import argparse
import asyncio
import io
import json
import os
import threading
import time
from pathlib import Path

import msgpack
import numpy as np
import torch
import uvicorn
from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import JSONResponse
from PIL import Image

from praxis.model import SamplerSettings
from praxis.pipeline import PraxisPipeline

PROTOCOL = "praxis-bridge/1"
# configs/serve_yam.yaml: the recommended settings of praxis-1-yam.
YAM_DEFAULTS = dict(num_steps=2, t_shift=1.0, cfg_scale=1.0, cfg_video_scale=1.0)
IMAGE_KEYS = ("image.exterior", "image.wrist_left", "image.wrist_right")


def nd(a: np.ndarray) -> dict:
    a = np.ascontiguousarray(a)
    return {"nd": str(a.dtype), "shape": list(a.shape), "data": a.tobytes()}


def from_nd(d) -> np.ndarray:
    if isinstance(d, dict) and "nd" in d:
        return np.frombuffer(d["data"], dtype=np.dtype(d["nd"])).reshape(d["shape"])
    return np.asarray(d)


def decode_images(v) -> np.ndarray:
    if isinstance(v, dict):
        return from_nd(v)
    frames = [np.asarray(Image.open(io.BytesIO(b)).convert("RGB")) for b in v]
    return np.stack(frames)


def jpeg(img: np.ndarray, q: int = 90) -> bytes:
    buf = io.BytesIO()
    Image.fromarray(img).save(buf, format="JPEG", quality=q)
    return buf.getvalue()


class Bridge:
    def __init__(self, args):
        t0 = time.time()
        self.args = args
        self.pipe = PraxisPipeline(
            checkpoint=args.checkpoint,
            vae_weights=args.vae,
            text_encoder=args.text_encoder,
            device="cuda",
            sampler=SamplerSettings(**YAM_DEFAULTS),
            routed_precision=args.routed_precision,
        )
        self.load_s = time.time() - t0
        self.lock = threading.Lock()
        self.busy = False
        self.calls = 0
        if not args.skip_warmup:
            self.warmup()

    def warmup(self) -> None:
        """Compile the kernels of context depths 0 and 1 (the first call of a process takes ~35 s)."""
        t0 = time.time()
        rng = np.random.default_rng(0)
        s = self.pipe.session(prompt="Pick up the cup", seed=0, skip_last_video=False)
        pose = np.array([0.6, 0.12, 0.5, 1, 0, 0, 0], np.float32)

        def obs(T):
            o = {k: rng.integers(0, 255, (T, 260, 416, 3), dtype=np.uint8) for k in IMAGE_KEYS}
            o["robot_state.left.ee_pose"] = np.tile(pose, (T, 1))
            o["robot_state.right.ee_pose"] = np.tile(pose * [1, -1, 1, 1, 1, 1, 1], (T, 1)).astype(np.float32)
            o["grip.left"] = np.zeros(T, np.float32)
            o["grip.right"] = np.zeros(T, np.float32)
            return o

        r = s.step(obs(1))
        s.decode_video(r)
        r = s.step(obs(len(r.commands) + 1))
        s.decode_video(r)
        torch.cuda.synchronize()
        self.warmup_s = time.time() - t0
        print(f"[bridge] warmup done in {self.warmup_s:.1f}s", flush=True)

    def health(self) -> dict:
        return {
            "protocol": PROTOCOL,
            "checkpoint": str(self.args.checkpoint),
            "embodiment": self.pipe.embodiment,
            "gpu": torch.cuda.get_device_name(0),
            "gpu_mem_gb": round(torch.cuda.memory_allocated() / 1e9, 1),
            "routed_precision": self.args.routed_precision,
            "busy": self.busy,
            "calls": self.calls,
            "load_s": round(self.load_s, 1),
        }

    def open(self, msg: dict):
        sampler = dict(YAM_DEFAULTS)
        sampler.update({k: v for k, v in (msg.get("sampler") or {}).items() if k in YAM_DEFAULTS})
        video = bool(msg.get("video", True))
        session = self.pipe.session(
            prompt=str(msg.get("prompt", "")),
            seed=int(msg.get("seed", 0)),
            max_context_chunks=int(msg.get("max_context_chunks", 1)),
            sampler=SamplerSettings(**sampler),
            skip_last_video=not video,
        )
        return session, video, {"sampler": sampler, "video": video, "seed": int(msg.get("seed", 0))}

    def step(self, session, video: bool, msg: dict) -> dict:
        t0 = time.time()
        raw = msg["obs"]
        obs = {}
        for k, v in raw.items():
            obs[k] = decode_images(v) if k.startswith("image.") else from_nd(v).astype(np.float32)
        if msg.get("task"):
            obs["task"] = str(msg["task"])
        t1 = time.time()
        with torch.inference_mode():
            r = session.step(obs)
            torch.cuda.synchronize()
        t2 = time.time()
        frames = []
        if video:
            with torch.inference_mode():
                v = session.decode_video(r)  # (N, 3, H, W) uint8
            v = v.permute(0, 2, 3, 1).contiguous().cpu().numpy()
            frames = [jpeg(f) for f in v]
        t3 = time.time()
        n = len(r.commands)
        left = np.zeros((n, 12), np.float32)
        right = np.zeros((n, 12), np.float32)
        grip = np.zeros((n, 2), np.float32)
        ts = np.zeros(n, np.float32)
        for i, c in enumerate(r.commands):
            for side, out in (("left", left), ("right", right)):
                out[i] = np.asarray(c[f"robot_command.{side}"]["pose"], np.float32).reshape(12)  # [xyz3, R_flat9]
            grip[i] = (c["target_grip.left"], c["target_grip.right"])
            ts[i] = c.get("timestamp", i / 15.0)
        self.calls += 1
        return {
            "ok": True, "op": "result", "rows": n, "left": nd(left), "right": nd(right),
            "grip": nd(grip), "t": nd(ts), "video": frames, "depth": int(r.depth), "seed": int(r.seed),
            "prompt": r.prompt,
            "timing": {"decode_obs_s": t1 - t0, "step_s": t2 - t1, "video_s": t3 - t2},
        }


def build_app(bridge: Bridge) -> FastAPI:
    app = FastAPI()
    gpu = asyncio.Lock()

    @app.get("/health")
    async def health():
        return JSONResponse(bridge.health())

    @app.websocket("/ws")
    async def ws(socket: WebSocket):
        await socket.accept()
        session = None
        video = True
        loop = asyncio.get_running_loop()
        try:
            while True:
                msg = msgpack.unpackb(await socket.receive_bytes(), raw=False)
                op = msg.get("op")
                try:
                    if op == "open":
                        session, video, settings = bridge.open(msg)
                        out = {"ok": True, "op": "opened", "protocol": PROTOCOL, "fps": 15.0,
                               "views": list(IMAGE_KEYS), "tile": [256, 416], "settings": settings}
                    elif op == "step":
                        if session is None:
                            raise RuntimeError("open a session first")
                        async with gpu:
                            bridge.busy = True
                            try:
                                out = await loop.run_in_executor(None, bridge.step, session, video, msg)
                            finally:
                                bridge.busy = False
                    elif op == "close":
                        session = None
                        out = {"ok": True, "op": "closed"}
                    elif op == "health":
                        out = {"ok": True, "op": "health", **bridge.health()}
                    else:
                        raise ValueError(f"unknown op {op!r}")
                except Exception as e:  # report, keep the socket
                    out = {"ok": False, "error": f"{type(e).__name__}: {e}"}
                await socket.send_bytes(msgpack.packb(out, use_bin_type=True))
                if op == "close":
                    break
        except WebSocketDisconnect:
            pass

    return app


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    root = Path(os.environ.get("PRAXIS_ROOT", Path.home() / "praxis-1"))
    ap.add_argument("--checkpoint", default=str(root / "checkpoints/praxis-1-yam"))
    ap.add_argument("--vae", default=str(root / "weights/Wan2.2_VAE.pth"))
    ap.add_argument("--text-encoder", default=str(root / "weights/Qwen3.5-2B"))
    ap.add_argument("--routed-precision", default="bf16", choices=["bf16", "nvfp4"])
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=8001)
    ap.add_argument("--skip-warmup", action="store_true")
    args = ap.parse_args()
    bridge = Bridge(args)
    print(f"[bridge] {json.dumps(bridge.health())}", flush=True)
    uvicorn.run(build_app(bridge), host=args.host, port=args.port, ws_max_size=256 * 1024 * 1024, log_level="info")


if __name__ == "__main__":
    main()
