"""PraxisPolicy: Runway Praxis-1 (bimanual YAM checkpoint) as an openyam-bench policy.

    import openyam_bench as yam
    from openyam_bench.policies.praxis import PraxisPolicy

    from openyam_bench.policy.runner import PolicyRunner

    bench = yam.connect("ssh://gpu-box")
    add_praxis_cameras(bench)                      # Praxis-calibrated 16:10 views (twin only)
    policy = PraxisPolicy(bench.description,
                          prompt="Pick up the cup from the center of the table, then place the cup on the tray")
    PolicyRunner(bench, policy, sync="sim").run(seconds=20)   # 15 Hz, one row per step

``select_action(obs)`` takes a LeRobot-style observation (``observation.state`` (14,) in the
bench's ``state_names`` order + ``observation.images.<camera>``) and returns the next 14-dim
absolute joint + ``finger_joint1`` target. Inside, it keeps a chunk queue: when the queue is
empty it sends the 15 Hz frame stack to Praxis (one call returns 21 rows on the first call of an
episode, 24 after = 1.6 s), converts each Cartesian row to joints with IK (seeded on the previous
row), and resamples the 15 Hz rows to the runner rate by linear joint interpolation (each row
spans ``runner_hz / 15`` ticks and lands exactly on the row target, as the Praxis sim does over
its substeps). The call blocks for the model (~1 s); in the sim, step the sim only after
``select_action`` returns (chunked execution: the arms hold during the call, as on Runway's robots).

This is the controls layer: the policy sends exactly what Praxis commands (no limits are added
here or in the server, CONTRACT "NO LIMITS").
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
from typing import Any, Sequence

import numpy as np

from ...geometry import Pose
from .client import DEFAULT_URL, PraxisClient, unjpeg
from .rig import FPS, SIDES, STACK_ROWS, RigFrame, add_praxis_cameras, finger_from_grip, grip_from_finger, to_view  # noqa: F401

# Praxis view key -> bench camera names, first match wins (the Praxis-calibrated views when the
# server renders them, else the bench cameras centre-cropped to 16:10).
DEFAULT_CAMERAS: dict[str, tuple[str, ...]] = {
    "image.exterior": ("praxis_top", "top"),
    "image.wrist_left": ("praxis_wrist_l", "wrist_l"),
    "image.wrist_right": ("praxis_wrist_r", "wrist_r"),
}
SHORT = {"left": "l", "right": "r"}


@dataclass
class ChunkRecord:
    """One Praxis call: what went in, what came out, and the joint plan it became."""

    index: int
    tick: int  # runner tick of the call
    rows: int
    depth: int
    rtt_s: float
    timing: dict
    grasp_targets: dict[str, np.ndarray]  # side -> (N, 4, 4) rig grasp poses
    joint_targets: np.ndarray  # (N, 14) state_names order
    ik_err_mm: np.ndarray  # (N, 2) position residual per arm
    video_jpeg: list[bytes] = field(default_factory=list)  # predicted canvas, one per row

    def predicted_frame(self, row: int) -> np.ndarray | None:
        if not self.video_jpeg:
            return None
        return unjpeg(self.video_jpeg[min(max(row, 0), len(self.video_jpeg) - 1)])


def unwrap(q: np.ndarray, ref: np.ndarray) -> np.ndarray:
    """The IK solution's 2*pi-equivalent closest to ``ref`` (the joints are continuous: no jumps)."""
    q = np.asarray(q, float)
    ref = np.asarray(ref, float)
    return ref + (q - ref + np.pi) % (2 * np.pi) - np.pi


def _flange_chain(arm):
    from ...control.kinematics import Chain

    from .rig import FLANGE_LINK

    c = Chain.from_urdf(arm.urdf, arm.base_link, FLANGE_LINK)
    c.rest = np.asarray(arm.home, dtype=np.float64)
    return c


class PraxisPolicy:
    def __init__(
        self,
        description,
        *,
        prompt: str = "",
        url: str = DEFAULT_URL,
        seed: int = 0,
        runner_hz: float = FPS,
        cameras: dict[str, Sequence[str]] | None = None,
        video: bool = True,
        sampler: dict | None = None,
        client: PraxisClient | None = None,
        ik_restarts: int = 4,
    ):
        self.description = description
        self.prompt = prompt
        self.url = url
        self.seed = int(seed)
        self.runner_hz = float(runner_hz)
        self.fps = self.runner_hz  # PolicyRunner reads policy.fps
        self.task = prompt
        sub = self.runner_hz / FPS
        if abs(sub - round(sub)) > 1e-6 or round(sub) < 1:
            raise ValueError(f"runner_hz must be a multiple of {FPS:g} Hz, got {runner_hz}")
        self.sub = int(round(sub))
        self.cameras = {k: tuple(v) for k, v in (cameras or DEFAULT_CAMERAS).items()}
        self.video = bool(video)
        self.sampler = sampler
        self.ik_restarts = int(ik_restarts)
        self.frame = RigFrame.from_description(description)
        self.names = list(description.state_names())
        self.idx = {
            s: ([self.names.index(f"{s}_joint{i}") for i in range(1, 7)], self.names.index(f"{s}_finger_joint1"))
            for s in SIDES
        }
        self.arms = {s: description.arms[s] for s in SIDES}
        # IK/FK on the J6 flange (link6): Praxis's grasp site is a fixed offset from it (rig.py).
        self.chains = {s: _flange_chain(self.arms[s]) for s in SIDES}
        self.bases = {s: self.arms[s].base.matrix for s in SIDES}
        self._client = client
        self.history: deque[dict] = deque(maxlen=STACK_ROWS)
        self.queue: deque[np.ndarray] = deque()
        self.chunks: list[ChunkRecord] = []
        self._since = 0
        self._tick = 0
        self._last_target: np.ndarray | None = None
        self._open = False

    # -- lifecycle -----------------------------------------------------------------------
    @property
    def client(self) -> PraxisClient:
        if self._client is None:
            self._client = PraxisClient(self.url)
        return self._client

    def reset(self, prompt: str | None = None, seed: int | None = None) -> None:
        """Start a new episode (a new Praxis session: fresh context window)."""
        if prompt is not None:
            self.prompt = self.task = prompt
        if seed is not None:
            self.seed = int(seed)
        self._open = False
        if self.prompt:  # else the first select_action opens the session with obs["task"]
            self.client.open(self.prompt, seed=self.seed, video=self.video, sampler=self.sampler)
            self._open = True
        self.history.clear()
        self.queue.clear()
        self.chunks = []
        self._since = 0
        self._tick = 0
        self._last_target = None

    def close(self) -> None:
        if self._client is not None:
            self._client.close()
            self._client = None
        self._open = False

    # -- observation mapping -------------------------------------------------------------
    def joints(self, state: np.ndarray, side: str) -> tuple[np.ndarray, float]:
        iq, ig = self.idx[side]
        state = np.asarray(state, dtype=np.float64)
        return state[iq], float(state[ig])

    def flange_world(self, side: str, q: np.ndarray) -> np.ndarray:
        return self.bases[side] @ self.chains[side].fk_matrix(np.asarray(q, float))

    def _camera(self, obs: dict, key: str) -> np.ndarray:
        for name in self.cameras[key]:
            k = f"observation.images.{name}"
            if k in obs:
                return to_view(obs[k])
        raise KeyError(f"no camera for {key}: tried {self.cameras[key]}; obs has "
                       f"{sorted(k for k in obs if k.startswith('observation.images.'))}")

    def praxis_row(self, obs: dict) -> dict:
        """One 15 Hz entry of the Praxis frame stack from one bench observation."""
        state = np.asarray(obs["observation.state"], dtype=np.float64)
        row: dict[str, Any] = {k: self._camera(obs, k) for k in self.cameras}
        for s in SIDES:
            q, finger = self.joints(state, s)
            row[f"robot_state.{s}.ee_pose"] = self.frame.pose7(self.flange_world(s, q), s)
            row[f"grip.{s}"] = np.float32(grip_from_finger(finger))
        row["_state"] = state
        return row

    def stack(self) -> dict[str, np.ndarray]:
        rows = list(self.history)
        return {k: np.stack([r[k] for r in rows]) for k in rows[0] if not k.startswith("_")}

    # -- the policy ------------------------------------------------------------------------
    def select_action(self, obs: dict) -> np.ndarray:
        if not self._open:
            self.reset(prompt=self.prompt or obs.get("task") or "")
        if self._since % self.sub == 0:
            self.history.append(self.praxis_row(obs))
        if not self.queue:
            self._call(np.asarray(obs["observation.state"], dtype=np.float64))
            self._since = 0
        action = self.queue.popleft()
        self._since += 1
        self._tick += 1
        self._last_target = action
        return action

    def _call(self, state: np.ndarray) -> None:
        res = self.client.step(self.stack())
        n = int(res["rows"])
        targets = np.zeros((n, len(self.names)))
        grasp = {s: np.zeros((n, 4, 4)) for s in SIDES}
        ik_err = np.zeros((n, 2))
        seed = {s: self.joints(state, s)[0] for s in SIDES}
        if self._last_target is not None:  # continue from what was commanded, not what was measured
            seed = {s: self._last_target[self.idx[s][0]] for s in SIDES}
        for i in range(n):
            for k, s in enumerate(SIDES):
                Tg = self.frame.command_matrix(res[s][i])
                grasp[s][i] = Tg
                T_base_l6 = np.linalg.inv(self.bases[s]) @ self.frame.flange_from_grasp(Tg, s)
                r = self.chains[s].ik(Pose.from_matrix(T_base_l6), seed=seed[s], restarts=self.ik_restarts)
                seed[s] = unwrap(r.q, seed[s])
                ik_err[i, k] = 1000.0 * float(r.position_error)
                iq, ig = self.idx[s]
                targets[i, iq] = seed[s]
                targets[i, ig] = float(finger_from_grip(res["grip"][i, k]))
        # 15 Hz rows -> runner ticks: each row spans `sub` ticks, linear in joint space,
        # landing exactly on the row target at its last tick.
        prev = self._last_target if self._last_target is not None else state.copy()
        for i in range(n):
            for k in range(self.sub):
                a = (k + 1) / self.sub
                self.queue.append(prev + (targets[i] - prev) * a)
            prev = targets[i]
        self.chunks.append(ChunkRecord(
            index=len(self.chunks), tick=self._tick, rows=n, depth=int(res.get("depth", 0)),
            rtt_s=float(res.get("rtt_s", 0.0)), timing=dict(res.get("timing", {})), grasp_targets=grasp,
            joint_targets=targets, ik_err_mm=ik_err, video_jpeg=list(res.get("video") or []),
        ))

    # -- for renders -------------------------------------------------------------------------
    def predicted_frame(self) -> np.ndarray | None:
        """The predicted canvas frame (top | left wrist | right wrist) for the row being executed."""
        if not self.chunks:
            return None
        c = self.chunks[-1]
        row = (self._since - 1) // self.sub
        return c.predicted_frame(row)
