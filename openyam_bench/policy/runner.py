"""Run a policy on the bench (twin or real robot) at a fixed control rate.

Any object with ``reset()`` and ``select_action(obs)`` is a policy (:class:`Policy`).
``select_action`` returns one action ``(14,)`` or an action chunk ``(k, 14)`` in the Anvil
converter layout (:attr:`Bench.state_names`: ``[left_finger_joint1, left_joint1..6,
right_finger_joint1, right_joint1..6]``, absolute joint targets in rad, gripper in m), the
exact layout of ``action`` in Anvil's LeRobot datasets. The runner streams the rows to
``bench.act`` at ``fps`` (absolute targets, applied as sent, like Anvil's inference node
publishing ``/follower_{l,r}_forward_position_controller/commands``).

Chunks: the runner executes ``n_action_steps`` rows (default: the whole chunk) and then asks
again. With ``async_inference=True`` the next chunk is computed on a worker thread while the
current one executes (re-queried when ``requery_at`` rows remain); rows that became stale
during inference are skipped (latency compensation, as Anvil's RTC ``inference_delay``).

Timing: ``sync="wall"`` paces by the wall clock (realtime sim or the real robot);
``sync="sim"`` pauses the twin and advances it exactly ``1/fps`` per action with
``sim.step`` (deterministic, as fast as the GPU allows).
"""

from __future__ import annotations

import threading
import time
from collections import deque
from dataclasses import dataclass, field
from typing import Any, Protocol, runtime_checkable

import numpy as np

__all__ = ["Policy", "PolicyRunner", "RunStats"]


@runtime_checkable
class Policy(Protocol):
    """What a policy implements. Optional attributes the runner honours if present:

    - ``fps: float`` control rate the policy was trained at (default 30, Anvil's rate)
    - ``cameras: list[str] | None`` bench cameras to put in the observation (None = all)
    - ``n_action_steps: int | None`` rows of a chunk to execute before re-querying
    - ``task: str`` language instruction for VLAs (also passed in ``obs["task"]``)
    """

    def reset(self) -> None: ...

    def select_action(self, obs: dict[str, Any]) -> np.ndarray: ...


@dataclass
class RunStats:
    steps: int = 0
    inferences: int = 0
    infer_ms: list[float] = field(default_factory=list)
    overruns: int = 0
    skipped_stale: int = 0
    seconds: float = 0.0

    def summary(self) -> dict:
        ms = np.asarray(self.infer_ms) if self.infer_ms else np.zeros(1)
        return {"steps": self.steps, "inferences": self.inferences, "infer_ms_mean": float(ms.mean()), "infer_ms_p95": float(np.percentile(ms, 95)),
                "overruns": self.overruns, "skipped_stale": self.skipped_stale, "seconds": self.seconds,
                "achieved_hz": self.steps / self.seconds if self.seconds else 0.0}


class PolicyRunner:
    """Drive ``bench`` with ``policy``.

    >>> runner = PolicyRunner(bench, MyPolicy(), fps=15)
    >>> runner.run(seconds=60)
    """

    def __init__(
        self,
        bench,
        policy: Policy | str,
        *,
        fps: float | None = None,
        task: str | None = None,
        cameras: list[str] | None = None,
        n_action_steps: int | None = None,
        async_inference: bool = False,
        requery_at: int = 0,
        sync: str = "wall",
        image_encoding: str = "raw",
        device: str = "cuda",
    ):
        if isinstance(policy, str):
            from . import load_policy

            policy = load_policy(policy, device=device, task=task)
        self.bench = bench
        self.policy = policy
        self.fps = float(fps or getattr(policy, "fps", None) or 30.0)
        self.task = task if task is not None else getattr(policy, "task", "") or ""
        self.cameras = cameras if cameras is not None else getattr(policy, "cameras", None)
        self.n_action_steps = n_action_steps if n_action_steps is not None else getattr(policy, "n_action_steps", None)
        self.async_inference = async_inference
        self.requery_at = requery_at
        if sync not in ("wall", "sim"):
            raise ValueError("sync must be 'wall' or 'sim'")
        self.sync = sync
        self.image_encoding = image_encoding
        self.stats = RunStats()
        self._queue: deque[np.ndarray] = deque()
        self._pending: tuple[threading.Thread, dict] | None = None
        self._step = 0

    # ------------------------------------------------------------------ observation
    def observe(self) -> dict[str, Any]:
        """One observation in LeRobot keys (+ ``task``, ``timestamp``)."""
        obs = self.bench.observe(images=True, encoding=self.image_encoding)
        if self.cameras is not None:
            for k in [k for k in obs if k.startswith("observation.images.")]:
                if k.split(".", 2)[2] not in self.cameras:
                    del obs[k]
        obs["observation.state"] = np.asarray(obs["observation.state"], dtype=np.float32)
        obs["task"] = self.task
        obs["timestamp"] = float(obs.get("t", 0.0))
        return obs

    def _infer(self, obs: dict) -> np.ndarray:
        t0 = time.perf_counter()
        a = np.asarray(self.policy.select_action(obs), dtype=np.float64)
        self.stats.infer_ms.append((time.perf_counter() - t0) * 1000)
        self.stats.inferences += 1
        if a.ndim == 1:
            a = a[None, :]
        n = len(self.bench.state_names)
        if a.shape[1] != n:
            raise ValueError(f"policy returned actions of width {a.shape[1]}, expected {n} ({self.bench.state_names})")
        if self.n_action_steps:
            a = a[: self.n_action_steps]
        return a

    def _start_async(self) -> None:
        obs = self.observe()
        box: dict = {"step": self._step}

        def work():
            try:
                box["chunk"] = self._infer(obs)
            except BaseException as e:  # noqa: BLE001
                box["error"] = e

        th = threading.Thread(target=work, daemon=True, name="policy-infer")
        th.start()
        self._pending = (th, box)

    def _next_action(self) -> np.ndarray:
        if not self.async_inference:
            if not self._queue:
                self._queue.extend(self._infer(self.observe()))
            return self._queue.popleft()
        if self._pending is None and len(self._queue) <= self.requery_at:
            self._start_async()
        if not self._queue and self._pending is not None:
            self._pending[0].join()
        if self._pending is not None and not self._pending[0].is_alive():
            box = self._pending[1]
            self._pending = None
            if "error" in box:
                raise box["error"]
            chunk = box["chunk"]
            stale = self._step - box["step"]  # rows whose time passed during inference
            self.stats.skipped_stale += max(0, min(stale, len(chunk) - 1))
            self._queue = deque(chunk[max(0, min(stale, len(chunk) - 1)):])
        return self._queue.popleft()

    # ------------------------------------------------------------------ loop
    def run(self, seconds: float | None = None, steps: int | None = None) -> dict:
        """Run until ``seconds`` (of robot/sim time at ``fps``) or ``steps`` actions."""
        if seconds is None and steps is None:
            raise ValueError("give seconds or steps")
        total = steps if steps is not None else int(round(seconds * self.fps))
        self.policy.reset()
        self._queue.clear()
        period = 1.0 / self.fps
        sim_steps = None
        if self.sync == "sim":
            if not self.bench.simulated:
                raise ValueError("sync='sim' needs the simulator")
            info = self.bench.sim.pause()
            sim_steps = max(1, int(round(period / info["dt"])))
        t0 = time.monotonic()
        try:
            for i in range(total):
                self._step = i
                a = self._next_action()
                self.bench.act(a)
                self.stats.steps += 1
                if sim_steps is not None:
                    self.bench.sim.step(sim_steps)
                else:
                    delay = t0 + (i + 1) * period - time.monotonic()
                    if delay > 0:
                        time.sleep(delay)
                    else:
                        self.stats.overruns += 1
        finally:
            self.stats.seconds = time.monotonic() - t0
            if sim_steps is not None:
                self.bench.sim.realtime()
        return self.stats.summary()
