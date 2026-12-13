"""LeRobot checkpoints (ACT, Diffusion Policy, SmolVLA, Pi0, Pi0.5) as a :class:`Policy`.

Loads checkpoints exactly like Anvil's inference node (anvil-embodied-ai
``lerobot_control/model_loader.py``): policy class by ``config.json`` ``type``, the
checkpoint's ``policy_preprocessor.json`` / ``policy_postprocessor.json`` pipelines, and
``anvil_config.json`` action types (``absolute`` | ``delta_obs_t`` | ``delta_sequential``,
``delta_exclude_joints``). Images are letterboxed to the model's input size like Anvil's
``image_worker.py``. A policy trained on real Anvil data runs on the twin unchanged, and back.
"""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

import numpy as np

__all__ = ["LeRobotPolicy", "letterbox"]


def letterbox(img: np.ndarray, width: int, height: int) -> np.ndarray:
    """Aspect-preserving resize onto a black (H, W, 3) canvas (Anvil ``image_utils``)."""
    h, w = img.shape[:2]
    if (w, h) == (width, height):
        return img
    from PIL import Image

    s = min(width / w, height / h)
    nw, nh = max(1, int(round(w * s))), max(1, int(round(h * s)))
    small = np.asarray(Image.fromarray(img).resize((nw, nh), Image.BILINEAR))
    out = np.zeros((height, width, 3), dtype=np.uint8)
    y0, x0 = (height - nh) // 2, (width - nw) // 2
    out[y0 : y0 + nh, x0 : x0 + nw] = small
    return out


class LeRobotPolicy:
    """``LeRobotPolicy("model_zoo/pour/act/checkpoints/last")`` (implements :class:`Policy`)."""

    def __init__(self, checkpoint: str | Path, *, device: str = "cuda", task: str | None = None, camera_map: dict[str, str] | None = None):
        import torch  # noqa: F401  (fail early with a clear error if torch is missing)

        path = Path(checkpoint)
        if not (path / "config.json").exists() and (path / "pretrained_model" / "config.json").exists():
            path = path / "pretrained_model"
        self.path = path
        self.device = device
        cfg = json.loads((path / "config.json").read_text())
        self.type = cfg.get("type")
        anvil = path / "anvil_config.json"
        self.anvil_cfg = json.loads(anvil.read_text()) if anvil.exists() else {}
        self.action_type = self._action_type(self.anvil_cfg)
        self.task = task or self.anvil_cfg.get("task_description") or ""
        self.camera_map = camera_map or {}
        self.policy = self._load_policy()
        self.pre, self.post = self._load_processors()
        feats = getattr(self.policy.config, "input_features", {}) or {}
        self.image_keys = [k for k in feats if k.startswith("observation.images.")]
        self.image_shapes = {k: tuple(feats[k].shape) for k in self.image_keys}
        self.cameras = [self.camera_map.get(k.split(".", 2)[2], k.split(".", 2)[2]) for k in self.image_keys]
        self.n_action_steps = getattr(self.policy.config, "n_action_steps", None) if self.action_type != "absolute" else None
        self.fps = float(self.anvil_cfg.get("fps", 30.0))
        self._exclude = list(self.anvil_cfg.get("delta_exclude_joints") or [])

    @staticmethod
    def _action_type(cfg: dict) -> str:
        t = cfg.get("action_type", "absolute")
        return "delta_obs_t" if t == "absolute" and cfg.get("use_delta_actions") else t

    def _load_policy(self):
        t = self.type
        if t == "act":
            from lerobot.policies.act.modeling_act import ACTPolicy as P
        elif t == "diffusion":
            from lerobot.policies.diffusion.modeling_diffusion import DiffusionPolicy as P
        elif t == "smolvla":
            from lerobot.policies.smolvla.modeling_smolvla import SmolVLAPolicy as P
        elif t == "pi0":
            from lerobot.policies.pi0.modeling_pi0 import PI0Policy as P
        elif t == "pi05":
            from lerobot.policies.pi05 import PI05Policy as P
        else:
            raise ValueError(f"unsupported policy type {t!r}")
        kw = {}
        if t in ("smolvla", "pi0", "pi05"):
            from lerobot.configs.policies import PreTrainedConfig

            c = PreTrainedConfig.from_pretrained(str(self.path))
            if hasattr(c, "compile_model"):
                c.compile_model = False
            kw["config"] = c
        p = P.from_pretrained(str(self.path), **kw).to(self.device)
        p.eval()
        return p

    def _load_processors(self):
        try:
            from lerobot.processor import PolicyProcessorPipeline
        except ImportError:
            return None, None
        if self.type in ("pi0", "pi05", "smolvla"):
            __import__(f"lerobot.policies.{self.type}.processor_{self.type}")
        pre = post = None
        if (self.path / "policy_preprocessor.json").exists():
            pre = PolicyProcessorPipeline.from_pretrained(str(self.path), config_filename="policy_preprocessor.json")
        if (self.path / "policy_postprocessor.json").exists():
            post = PolicyProcessorPipeline.from_pretrained(str(self.path), config_filename="policy_postprocessor.json")
        for proc in (pre, post):
            if proc is not None and hasattr(proc, "to"):
                try:
                    proc.to(self.device)
                except (TypeError, AttributeError):
                    pass
        return pre, post

    # ------------------------------------------------------------------ Policy
    def reset(self) -> None:
        if hasattr(self.policy, "reset"):
            self.policy.reset()
        for proc in (self.pre, self.post):
            if proc is not None and hasattr(proc, "reset"):
                proc.reset()

    def _batch(self, obs: dict[str, Any]) -> dict[str, Any]:
        import torch

        b: dict[str, Any] = {"observation.state": torch.as_tensor(np.asarray(obs["observation.state"], np.float32)).unsqueeze(0).to(self.device)}
        for key in self.image_keys:
            cam = self.camera_map.get(key.split(".", 2)[2], key.split(".", 2)[2])
            img = obs[f"observation.images.{cam}"]
            c, h, w = self.image_shapes[key]
            img = letterbox(np.asarray(img, np.uint8), w, h)
            b[key] = torch.from_numpy(img).permute(2, 0, 1).float().div(255.0).unsqueeze(0).to(self.device)
        b["task"] = obs.get("task") or self.task
        return b

    def select_action(self, obs: dict[str, Any]) -> np.ndarray:
        import torch

        batch = self._batch(obs)
        if self.pre is not None:
            batch = self.pre(batch)
        with torch.inference_mode():
            if self.action_type == "absolute":
                act = self.policy.select_action(batch)
            else:
                act = self.policy.predict_action_chunk(batch)
        if self.post is not None:
            act = self.post(act)
        a = act.detach().float().cpu().numpy()
        a = a.reshape(-1, a.shape[-1])
        if self.action_type != "absolute":
            a = self._restore(a, np.asarray(obs["observation.state"], np.float64))
        return a[0] if self.action_type == "absolute" else a

    def _restore(self, chunk: np.ndarray, obs_t: np.ndarray) -> np.ndarray:
        """Anvil ``delta_restore.restore_delta_chunk``."""
        from ..description import default_description

        d = chunk.shape[1]
        names = default_description().state_names()
        # exclusions are joint names (e.g. "finger_joint1", every arm) or integer indices
        excl = {i for i, n in enumerate(names) if any(str(e) == str(i) or n.endswith(str(e)) for e in self._exclude)}
        keep = [i for i in range(d) if i not in excl]
        out = chunk.astype(np.float64).copy()
        if self.action_type == "delta_obs_t":
            out[:, keep] = obs_t[keep] + chunk[:, keep]
        elif self.action_type == "delta_sequential":
            out[:, keep] = obs_t[keep] + np.cumsum(chunk[:, keep], axis=0)
        return out
