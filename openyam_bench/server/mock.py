"""``mock`` backend: a pure-numpy stand-in for the bench (no GPU, no Isaac).

Joints track their targets with a short first-order time constant (no limits of any kind);
the gripper follows a first-order lag and stops on a prop placed between the fingers;
cameras render a wireframe of both arms, the props and a floor grid with the real pinhole
model, so camera-driven code (and recording) can be exercised anywhere. Props are kinematic
(they stay where you put them; a prop grasped by a closed gripper follows the TCP).
"""

from __future__ import annotations

import time
from typing import Any

import numpy as np

from ..description import ARM_SIDES, BenchDescription
from ..geometry import Pose
from ..types import CameraFrame, PropState
from .backend import ArmCommand, Backend, JointReading, PropSpec

__all__ = ["MockBackend"]



class MockBackend(Backend):
    kind = "mock"
    capabilities = frozenset({"velocity", "effort", "depth", "world", "sim", "cameras"})

    def __init__(self, description: BenchDescription, *, tau_s: float = 0.02, seed: int = 0):
        super().__init__(description)
        self.tau_s = tau_s
        self._t = 0.0
        self._rng = np.random.default_rng(seed)
        self._q = {s: np.asarray(description.arms[s].home, dtype=float) for s in ARM_SIDES}
        self._dq = {s: np.zeros(6) for s in ARM_SIDES}
        self._tau = {s: np.zeros(6) for s in ARM_SIDES}
        self._g = {s: float(description.arms[s].home_gripper) for s in ARM_SIDES}
        self._gd = {s: 0.0 for s in ARM_SIDES}
        self._gt = {s: 0.0 for s in ARM_SIDES}
        self._cmd: dict[str, ArmCommand] = {}
        self._props: dict[str, dict[str, Any]] = {}
        self._initial: dict[str, list[float]] = {}
        self._attached: dict[str, tuple[str, Pose]] = {}  # prop -> (side, tcp->prop)
        self._chains = {s: description.arms[s].chain() for s in ARM_SIDES}
        self._hand_chains = {s: description.arms[s].hand_chain() for s in ARM_SIDES}
        self._bases = {s: description.arms[s].base for s in ARM_SIDES}

    def now(self) -> float:
        return self._t

    def read(self) -> dict[str, JointReading]:
        return {s: JointReading(self._q[s].copy(), self._dq[s].copy(), self._tau[s].copy(), self._g[s], self._gd[s], self._gt[s]) for s in ARM_SIDES}

    def write(self, commands: dict[str, ArmCommand]) -> None:
        self._cmd = commands

    def set_joint_state(self, side: str, q: np.ndarray, gripper_q: float) -> None:
        self._q[side] = np.asarray(q, dtype=float).copy()
        self._dq[side] = np.zeros(6)
        self._g[side] = float(gripper_q)

    def tick(self) -> None:
        dt = self.dt
        for s in ARM_SIDES:
            c = self._cmd.get(s)
            if c is None:
                continue
            a = self.description.arms[s]
            if c.mode == "effort" and c.tau is not None:
                # unit-inertia, viscous joints: enough to see torques do something
                self._dq[s] = self._dq[s] + (c.tau - 2.0 * self._dq[s]) * dt
                self._tau[s] = c.tau.copy()
            else:
                # first-order tracking (time constant tau_s), unlimited (CONTRACT: no limits)
                k = min(1.0, dt / self.tau_s)
                v = c.dq + (c.q - self._q[s]) * k / dt
                self._tau[s] = np.asarray(a.kp[:6]) * (c.q - self._q[s]) - np.asarray(a.kd[:6]) * self._dq[s]
                self._dq[s] = v
            self._q[s] = self._q[s] + self._dq[s] * dt
            # gripper: slew towards target, stall on a prop between the fingers
            g = self._g[s]
            target = c.gripper_q
            stop = self._jaw_obstacle(s)
            if stop is not None and target < stop:
                target = stop
            # first-order gripper dynamics (time constant 4 x tau_s), no rate limit
            dg = (target - g) * min(1.0, dt / (4 * self.tau_s))
            self._gd[s] = dg / dt
            self._g[s] = float(g + dg)
            self._gt[s] = float(c.gripper_torque if c.gripper_q < self._g[s] - 1e-4 else 0.0)
        # attached props follow their TCP
        for name, (side, rel) in list(self._attached.items()):
            if self._g[side] > self._jaw_width_of(name) / 2 + 0.004:
                del self._attached[name]  # released
                continue
            self._props[name]["pose"] = (self._tcp(side) @ rel).to_list()
        self._t += dt

    # --- grasp helpers ------------------------------------------------------------
    def _tcp(self, side: str) -> Pose:
        return self._bases[side] @ self._chains[side].fk(self._q[side])

    def _jaw_width_of(self, name: str) -> float:
        p = self._props[name]
        sz = p["size"]
        return float(2 * sz[0] if p["kind"] in ("sphere", "cylinder") else min(sz[0], sz[1]))

    def _jaw_obstacle(self, side: str) -> float | None:
        """finger_joint1 at which the fingers touch a prop centred in the jaws, if any."""
        tcp = self._tcp(side)
        for name, p in self._props.items():
            if p["kind"] == "fixed":
                continue
            d = np.linalg.norm(np.asarray(p["pose"][:3]) - tcp.position)
            if d < 0.03:
                half = self._jaw_width_of(name) / 2
                if name not in self._attached and self._g[side] <= half + 0.002:
                    self._attached[name] = (side, tcp.inverse() @ Pose.from_list(p["pose"]))
                return half
        return None

    # --- cameras --------------------------------------------------------------------
    def camera_pose(self, name: str) -> Pose:
        cd = self.description.cameras[name]
        # optical frames (+z forward, +x right, +y down) from the description (spec URDF frames)
        local = Pose.from_list(cd.mount_pose) if cd.mount_pose else Pose()
        if cd.mount in ("bracket", "world", ""):
            return local
        side = "left" if "_l_" in cd.mount or cd.mount.endswith("_l") else "right"
        hand = self._hand_chains[side].fk(self._q[side])
        return self._bases[side] @ hand @ local

    def add_camera(self, cd) -> None:
        self.description.cameras[cd.name] = cd

    def remove_camera(self, name: str) -> None:
        del self.description.cameras[name]

    def read_camera(self, name: str, depth: bool = False) -> CameraFrame:
        cd = self.description.cameras.get(name)
        if cd is None:
            raise KeyError(name)
        K = cd.intrinsics
        pose = self.camera_pose(name)
        img = np.full((cd.height, cd.width, 3), (24, 26, 30), dtype=np.uint8)
        dep = np.full((cd.height, cd.width), np.inf, dtype=np.float32) if depth else None
        W2C = pose.inverse()
        # floor grid
        for x in np.arange(-0.4, 1.01, 0.1):
            _seg(img, dep, K, W2C, [x, -0.8, 0], [x, 0.8, 0], (55, 60, 66))
        for y in np.arange(-0.8, 0.81, 0.1):
            _seg(img, dep, K, W2C, [-0.4, y, 0], [1.0, y, 0], (55, 60, 66))
        colors = {"left": (90, 170, 255), "right": (255, 170, 90)}
        for s in ARM_SIDES:
            fr = self._chains[s].frames(self._q[s])
            pts = [self._bases[s].position] + [self._bases[s].apply(f[:3, 3]) for f in fr]
            for a, b in zip(pts[:-1], pts[1:]):
                _seg(img, dep, K, W2C, a, b, colors[s], thick=2)
            # fingers
            tcp = self._bases[s] @ Pose.from_matrix(fr[-1])
            g = self._g[s]
            for sign in (-1, 1):
                p0 = tcp.apply([0, sign * g, -0.06])
                p1 = tcp.apply([0, sign * g, 0.0])
                _seg(img, dep, K, W2C, p0, p1, (230, 230, 230), thick=2)
        for p in self._props.values():
            c = tuple(int(255 * v) for v in p["color"][:3])
            pose = Pose.from_list(p["pose"])
            sz = np.asarray(p["size"], dtype=float)
            half = (sz if p["kind"] == "box" else np.array([sz[0], sz[0], sz[-1] if p["kind"] == "cylinder" else sz[0]])) / (2 if p["kind"] == "box" else 1)
            corners = np.array([[sx, sy, sz_] for sx in (-1, 1) for sy in (-1, 1) for sz_ in (-1, 1)]) * half
            wc = pose.apply(corners)
            for i in range(8):
                for j in range(i + 1, 8):
                    if bin(i ^ j).count("1") == 1:
                        _seg(img, dep, K, W2C, wc[i], wc[j], c, thick=2)
        if dep is not None:
            dep[np.isinf(dep)] = 0.0
        return CameraFrame(name=name, t=self._t, rgb=img, depth=dep, K=K, pose=pose)

    # --- world -----------------------------------------------------------------------
    def world_list(self) -> list[PropState]:
        return [PropState(n, p["kind"], Pose.from_list(p["pose"]), np.zeros(3), np.zeros(3), {"size": p["size"], "mass": p["mass"]}) for n, p in self._props.items()]

    def world_spawn(self, spec: PropSpec) -> PropState:
        self._props[spec.name] = {"kind": spec.kind, "size": list(spec.size), "pose": list(spec.pose), "mass": spec.mass, "color": list(spec.color)}
        self._initial[spec.name] = list(spec.pose)
        return [p for p in self.world_list() if p.name == spec.name][0]

    def world_remove(self, name: str) -> None:
        self._props.pop(name)
        self._initial.pop(name, None)
        self._attached.pop(name, None)

    def world_set_pose(self, name: str, pose: Pose) -> None:
        self._props[name]["pose"] = pose.to_list()
        self._attached.pop(name, None)

    def world_reset(self) -> None:
        for n, pose in self._initial.items():
            if n in self._props:
                self._props[n]["pose"] = list(pose)
        self._attached.clear()

    def world_fluid(self, container: str) -> dict[str, Any]:
        if container not in self._props:
            raise KeyError(container)
        return {"container": container, "inside": 0, "total": 0, "fraction": 0.0, "note": "mock backend has no fluid"}

    def reset(self, seed: int | None = None) -> None:
        if seed is not None:
            self._rng = np.random.default_rng(seed)
        self.world_reset()
        for s in ARM_SIDES:
            self._dq[s] = np.zeros(6)


def _project(K: np.ndarray, W2C: Pose, p: np.ndarray) -> tuple[float, float, float]:
    c = W2C.apply(np.asarray(p, dtype=float))
    if c[2] <= 1e-3:
        return np.nan, np.nan, c[2]
    return K[0, 0] * c[0] / c[2] + K[0, 2], K[1, 1] * c[1] / c[2] + K[1, 2], c[2]


def _seg(img, dep, K, W2C, a, b, color, thick: int = 1) -> None:
    """Draw a 3D segment (clipped to z > 0) with per-pixel depth test."""
    ca = W2C.apply(np.asarray(a, dtype=float))
    cb = W2C.apply(np.asarray(b, dtype=float))
    near = 0.02
    if ca[2] < near and cb[2] < near:
        return
    if ca[2] < near or cb[2] < near:
        t = (near - ca[2]) / (cb[2] - ca[2])
        cut = ca + t * (cb - ca)
        if ca[2] < near:
            ca = cut
        else:
            cb = cut
    h, w = img.shape[:2]
    ua, va = K[0, 0] * ca[0] / ca[2] + K[0, 2], K[1, 1] * ca[1] / ca[2] + K[1, 2]
    ub, vb = K[0, 0] * cb[0] / cb[2] + K[0, 2], K[1, 1] * cb[1] / cb[2] + K[1, 2]
    n = int(min(4000, max(abs(ub - ua), abs(vb - va)) + 1))
    if n <= 0:
        return
    ts = np.linspace(0, 1, n)
    us = (ua + ts * (ub - ua)).astype(int)
    vs = (va + ts * (vb - va)).astype(int)
    zs = (ca[2] + ts * (cb[2] - ca[2])).astype(np.float32)
    for du in range(thick):
        for dv in range(thick):
            u, v = us + du, vs + dv
            ok = (u >= 0) & (u < w) & (v >= 0) & (v < h)
            if dep is not None:
                uu, vv, zz = u[ok], v[ok], zs[ok]
                closer = zz < dep[vv, uu]
                dep[vv[closer], uu[closer]] = zz[closer]
                img[vv[closer], uu[closer]] = color
            else:
                img[v[ok], u[ok]] = color
