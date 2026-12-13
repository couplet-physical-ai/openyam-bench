"""Serial-chain kinematics for one OpenYAM arm (numpy only, no ROS, no Isaac).

The chain is read from the arm URDF (``joint1``..``joint6`` + a fixed TCP), so the
same numbers drive the simulator, the server-side IK and the client-side helpers.

- :meth:`Chain.fk` returns the TCP pose in the arm base frame (``link0``).
- :meth:`Chain.jacobian` is the 6xN geometric Jacobian (linear; angular) in the base frame.
- :meth:`Chain.ik` is Levenberg-Marquardt damped least squares with random restarts.
  Near-seed solve: ~1 ms, error < 0.1 mm / 1 mrad.

No joint limits are read, stored or enforced (CONTRACT: no limits in shared motion code);
the solver prefers the solution closest to the seed.
"""

from __future__ import annotations

import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path
from typing import Sequence

import numpy as np

from ..geometry import Pose, rotation_error, rpy_to_matrix

__all__ = ["JointSpec", "Chain", "IKResult", "IKError"]


class IKError(RuntimeError):
    """No joint configuration reaches the requested pose within tolerance."""


@dataclass(frozen=True)
class JointSpec:
    """One URDF joint along the chain (fixed joints are folded into ``origin``)."""

    name: str
    type: str  # "revolute" | "prismatic" | "continuous" | "fixed"
    origin: np.ndarray  # 4x4, parent link -> joint frame at q = 0
    axis: np.ndarray  # (3,) unit, in the joint frame

    def motion(self, q: float) -> np.ndarray:
        T = np.eye(4)
        if self.type in ("revolute", "continuous"):
            K = _skew(self.axis)
            T[:3, :3] += np.sin(q) * K + (1.0 - np.cos(q)) * (K @ K)
        elif self.type == "prismatic":
            T[:3, 3] = self.axis * q
        return T


@dataclass
class IKResult:
    q: np.ndarray
    position_error: float  # m
    rotation_error: float  # rad
    iterations: int
    success: bool


def _skew(a: np.ndarray) -> np.ndarray:
    return np.array([[0.0, -a[2], a[1]], [a[2], 0.0, -a[0]], [-a[1], a[0], 0.0]])


def _origin(xyz: Sequence[float], rpy: Sequence[float]) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = rpy_to_matrix(*rpy)
    T[:3, 3] = xyz
    return T


def _floats(s: str | None, default: str) -> list[float]:
    return [float(v) for v in (s or default).split()]


@dataclass
class Chain:
    """Kinematic chain from ``base_link`` to ``tip_link`` (plus a fixed ``tcp`` offset)."""

    joints: list[JointSpec]
    base_link: str
    tip_link: str
    tcp: np.ndarray = field(default_factory=lambda: np.eye(4))  # tip_link -> TCP
    rest: np.ndarray | None = None  # preferred configuration for the IK nullspace

    # -- construction -------------------------------------------------------------------
    @classmethod
    def from_urdf(
        cls,
        urdf: str | Path,
        base_link: str,
        tip_link: str,
        tcp: Pose | None = None,
        joint_prefix: str = "",
    ) -> "Chain":
        """Parse ``urdf`` (path or XML text) and extract the movable joints between two links.

        ``joint_prefix`` is stripped from joint names, so a bimanual URDF with
        ``follower_l_joint1`` yields chain joints named ``joint1``.
        """
        text = Path(urdf).read_text() if _looks_like_path(urdf) else str(urdf)
        root = ET.fromstring(text)
        by_child: dict[str, ET.Element] = {}
        for j in root.findall("joint"):
            by_child[j.find("child").attrib["link"]] = j
        # walk tip -> base
        path: list[ET.Element] = []
        link = tip_link
        while link != base_link:
            if link not in by_child:
                raise ValueError(f"no joint chain from {base_link!r} to {tip_link!r} (stuck at {link!r})")
            j = by_child[link]
            path.append(j)
            link = j.find("parent").attrib["link"]
        path.reverse()
        joints: list[JointSpec] = []
        pending = np.eye(4)  # accumulated fixed transforms
        for j in path:
            o = j.find("origin")
            T = _origin(
                _floats(o.attrib.get("xyz") if o is not None else None, "0 0 0"),
                _floats(o.attrib.get("rpy") if o is not None else None, "0 0 0"),
            )
            jtype = j.attrib["type"]
            if jtype == "fixed":
                pending = pending @ T
                continue
            if j.find("mimic") is not None:
                pending = pending @ T  # mimic joints are not independent DoF of a serial chain
                continue
            ax = j.find("axis")
            axis = np.array(_floats(ax.attrib.get("xyz") if ax is not None else None, "1 0 0"))
            axis = axis / np.linalg.norm(axis)
            name = j.attrib["name"]
            if joint_prefix and name.startswith(joint_prefix):
                name = name[len(joint_prefix):]
            joints.append(JointSpec(name=name, type=jtype, origin=pending @ T, axis=axis))
            pending = np.eye(4)
        tcp_T = pending @ (tcp.matrix if tcp is not None else np.eye(4))
        return cls(joints=joints, base_link=base_link, tip_link=tip_link, tcp=tcp_T)

    # -- properties ---------------------------------------------------------------------
    @property
    def dof(self) -> int:
        return len(self.joints)

    @property
    def joint_names(self) -> list[str]:
        return [j.name for j in self.joints]

    # -- forward kinematics -------------------------------------------------------------
    def frames(self, q: Sequence[float]) -> list[np.ndarray]:
        """4x4 joint frames in the base frame (after each joint's motion), then the TCP."""
        q = np.asarray(q, dtype=np.float64).reshape(-1)
        if q.shape[0] != self.dof:
            raise ValueError(f"expected {self.dof} joint values, got {q.shape[0]}")
        T = np.eye(4)
        out = []
        for j, qi in zip(self.joints, q):
            T = T @ j.origin @ j.motion(qi)
            out.append(T.copy())
        out.append(T @ self.tcp)
        return out

    def fk_matrix(self, q: Sequence[float]) -> np.ndarray:
        return self.frames(q)[-1]

    def fk(self, q: Sequence[float]) -> Pose:
        """TCP pose in the arm base frame."""
        return Pose.from_matrix(self.fk_matrix(q))

    def jacobian(self, q: Sequence[float]) -> np.ndarray:
        """6xN geometric Jacobian of the TCP, rows ``[v; w]`` in the base frame."""
        return self._jacobian_from_frames(self.frames(q))

    # -- inverse kinematics -------------------------------------------------------------
    def ik(
        self,
        target: Pose,
        seed: Sequence[float] | None = None,
        *,
        position_only: bool = False,
        tol_m: float = 1e-4,
        tol_rad: float = 1e-3,
        max_iters: int = 200,
        restarts: int = 8,
        damping: float = 1e-2,
        rng: np.random.Generator | None = None,
        raise_on_fail: bool = False,
    ) -> IKResult:
        """Damped-least-squares IK for the TCP.

        Tries ``seed`` (or the rest pose) first, then ``restarts`` random seeds in
        ``[-pi, pi]``, and returns the converged solution closest to the seed.
        """
        rng = rng or np.random.default_rng(0)
        seed_q = np.asarray(seed if seed is not None else (self.rest if self.rest is not None else np.zeros(self.dof)), dtype=np.float64).copy()
        seeds = [seed_q]
        if self.rest is not None and seed is not None:
            seeds.append(np.asarray(self.rest, dtype=np.float64).copy())
        for _ in range(restarts):
            seeds.append(rng.uniform(-np.pi, np.pi, self.dof))
        best: IKResult | None = None
        for s in seeds:
            r = self._dls(target, s, position_only, tol_m, tol_rad, max_iters, damping)
            if r.success:
                if best is None or not best.success or np.linalg.norm(r.q - seed_q) < np.linalg.norm(best.q - seed_q):
                    best = r
                if s is seeds[0]:
                    break  # converged from the user's seed: keep continuity, stop
            elif best is None or (not best.success and r.position_error + 0.1 * r.rotation_error < best.position_error + 0.1 * best.rotation_error):
                best = r
        assert best is not None
        if raise_on_fail and not best.success:
            raise IKError(
                f"IK failed: residual {best.position_error * 1000:.2f} mm / {np.degrees(best.rotation_error):.2f} deg"
            )
        return best

    def _dls(self, target: Pose, q0: np.ndarray, position_only: bool, tol_m: float, tol_rad: float, max_iters: int, lam: float) -> IKResult:
        """Levenberg-Marquardt style DLS: damping shrinks with the error (fast final convergence),
        a nullspace pull to the rest pose only when the task is redundant (position-only)."""
        q = q0.copy()
        Rt = target.rotation
        pt = target.position
        rest = self.rest if self.rest is not None else np.zeros(self.dof)
        ep = er = np.inf
        it = 0
        m = 3 if position_only else 6
        I_m = np.eye(m)
        for it in range(1, max_iters + 1):
            fr = self.frames(q)
            T = fr[-1]
            dp = pt - T[:3, 3]
            dr = np.zeros(3) if position_only else rotation_error(T[:3, :3], Rt)
            ep, er = float(np.linalg.norm(dp)), float(np.linalg.norm(dr))
            if ep < tol_m and (position_only or er < tol_rad):
                return IKResult(self._unwrap(q, q0), ep, er, it, True)
            J = self._jacobian_from_frames(fr)
            e = dp if position_only else np.concatenate([dp, 0.5 * dr])  # weight: 1 rad ~ 0.5 m
            if not position_only:
                J = J.copy()
                J[3:] *= 0.5
            n = float(np.linalg.norm(e))
            if n > 0.1:
                e = e * (0.1 / n)
            lam2 = (lam * lam) * min(1.0, n / 0.02) + 1e-9
            Jm = J[:m]
            A = Jm @ Jm.T + lam2 * I_m
            dq = Jm.T @ np.linalg.solve(A, e)
            if position_only:
                Jp = Jm.T @ np.linalg.solve(A, Jm)
                dq += 0.1 * (np.eye(self.dof) - Jp) @ (rest - q)
            q = q + dq
        return IKResult(q, ep, er, it, False)

    def _unwrap(self, q: np.ndarray, ref: np.ndarray) -> np.ndarray:
        """Shift revolute angles by multiples of 2*pi to the equivalent closest to ``ref``
        (same pose, smallest motion; not a limit)."""
        out = q.copy()
        for i, j in enumerate(self.joints):
            if j.type in ("revolute", "continuous"):
                out[i] = ref[i] + (q[i] - ref[i] + np.pi) % (2 * np.pi) - np.pi
        return out

    def _jacobian_from_frames(self, fr: list[np.ndarray]) -> np.ndarray:
        p_tcp = fr[-1][:3, 3]
        J = np.zeros((6, self.dof))
        for i, (j, T) in enumerate(zip(self.joints, fr[:-1])):
            z = T[:3, :3] @ j.axis
            if j.type == "prismatic":
                J[:3, i] = z
            else:
                J[:3, i] = np.cross(z, p_tcp - T[:3, 3])
                J[3:, i] = z
        return J


def _looks_like_path(s: str | Path) -> bool:
    if isinstance(s, Path):
        return True
    return "<" not in s and len(s) < 4096
