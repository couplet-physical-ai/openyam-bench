"""Time-parametrized joint trajectories (numpy only).

- :class:`Trajectory` holds ``times`` (N,), ``positions`` (N, dof) and optional
  ``velocities``; :meth:`Trajectory.sample` interpolates with cubic Hermite splines
  (C1), so streaming it at any control rate is smooth.
- :func:`min_jerk` plans a rest-to-rest quintic (the profile used by :meth:`Arm.move_joints`).
  With ``duration`` given it is used exactly; otherwise the duration comes from a
  *nominal* peak speed/acceleration (timing defaults, never clamps).
- :func:`retime` time-parametrizes a waypoint path at a nominal speed/acceleration.
- :func:`cartesian_line` builds a straight-line TCP path and solves IK along it.

No limits: nothing here clamps, stretches or rejects a motion (CONTRACT).
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Sequence

import numpy as np

from ..geometry import Pose
from .kinematics import Chain, IKError

__all__ = ["Trajectory", "min_jerk", "retime", "cartesian_line", "min_jerk_duration"]

# peak |velocity| and |acceleration| of the unit quintic s(t) = 10t^3 - 15t^4 + 6t^5
_QV = 1.875
_QA = 5.773502691896258


@dataclass
class Trajectory:
    """A joint-space trajectory, times in seconds starting at 0."""

    times: np.ndarray
    positions: np.ndarray
    velocities: np.ndarray | None = None

    def __post_init__(self) -> None:
        self.times = np.asarray(self.times, dtype=np.float64).reshape(-1)
        self.positions = np.asarray(self.positions, dtype=np.float64)
        if self.positions.ndim == 1:
            self.positions = self.positions[:, None]
        if self.positions.shape[0] != self.times.shape[0]:
            raise ValueError("times and positions must have the same length")
        if self.times.shape[0] < 1:
            raise ValueError("a trajectory needs at least one point")
        if np.any(np.diff(self.times) <= 0):
            raise ValueError("trajectory times must be strictly increasing")
        if self.velocities is None:
            self.velocities = _fd_velocities(self.times, self.positions)
        else:
            self.velocities = np.asarray(self.velocities, dtype=np.float64).reshape(self.positions.shape)

    @property
    def duration(self) -> float:
        return float(self.times[-1] - self.times[0])

    @property
    def dof(self) -> int:
        return int(self.positions.shape[1])

    def sample(self, t: float) -> tuple[np.ndarray, np.ndarray]:
        """``(q, dq)`` at time ``t`` (clamped to the trajectory span)."""
        ts = self.times
        if t <= ts[0]:
            return self.positions[0].copy(), np.zeros(self.dof) if len(ts) > 1 else self.velocities[0].copy()
        if t >= ts[-1]:
            return self.positions[-1].copy(), np.zeros(self.dof)
        i = int(np.searchsorted(ts, t, side="right") - 1)
        h = ts[i + 1] - ts[i]
        s = (t - ts[i]) / h
        p0, p1 = self.positions[i], self.positions[i + 1]
        v0, v1 = self.velocities[i] * h, self.velocities[i + 1] * h
        s2, s3 = s * s, s * s * s
        h00, h10, h01, h11 = 2 * s3 - 3 * s2 + 1, s3 - 2 * s2 + s, -2 * s3 + 3 * s2, s3 - s2
        q = h00 * p0 + h10 * v0 + h01 * p1 + h11 * v1
        d00, d10, d01, d11 = 6 * s2 - 6 * s, 3 * s2 - 4 * s + 1, -6 * s2 + 6 * s, 3 * s2 - 2 * s
        dq = (d00 * p0 + d10 * v0 + d01 * p1 + d11 * v1) / h
        return q, dq

    def resample(self, rate_hz: float) -> "Trajectory":
        """Uniformly resampled copy (e.g. for a 30 Hz policy action stream)."""
        n = max(2, int(np.ceil(self.duration * rate_hz)) + 1)
        ts = np.linspace(self.times[0], self.times[-1], n)
        qs, vs = zip(*(self.sample(t) for t in ts))
        return Trajectory(ts - ts[0], np.array(qs), np.array(vs))

    def to_wire(self) -> dict:
        return {"times": self.times.tolist(), "positions": self.positions.tolist(), "velocities": self.velocities.tolist()}

    @classmethod
    def from_wire(cls, d: dict) -> "Trajectory":
        return cls(np.asarray(d["times"]), np.asarray(d["positions"]), None if d.get("velocities") is None else np.asarray(d["velocities"]))


def _fd_velocities(ts: np.ndarray, qs: np.ndarray) -> np.ndarray:
    """Catmull-Rom style velocities; zero at both ends (rest-to-rest)."""
    v = np.zeros_like(qs)
    if len(ts) > 2:
        v[1:-1] = (qs[2:] - qs[:-2]) / (ts[2:] - ts[:-2])[:, None]
        # don't overshoot at direction reversals
        d_prev = qs[1:-1] - qs[:-2]
        d_next = qs[2:] - qs[1:-1]
        v[1:-1][np.sign(d_prev) != np.sign(d_next)] = 0.0
    return v


def min_jerk_duration(q0: Sequence[float], q1: Sequence[float], peak_vel: Sequence[float] | float, peak_acc: Sequence[float] | float, min_duration: float = 0.05) -> float:
    """Quintic duration whose peak joint speed/acceleration equal the given nominal values."""
    d = np.abs(np.asarray(q1, dtype=np.float64) - np.asarray(q0, dtype=np.float64))
    vmax = np.broadcast_to(np.asarray(peak_vel, dtype=np.float64), d.shape)
    amax = np.broadcast_to(np.asarray(peak_acc, dtype=np.float64), d.shape)
    with np.errstate(divide="ignore", invalid="ignore"):
        tv = np.where(vmax > 0, _QV * d / vmax, 0.0)
        ta = np.where(amax > 0, np.sqrt(_QA * d / amax), 0.0)
    return float(max(min_duration, np.max(tv, initial=0.0), np.max(ta, initial=0.0)))


def min_jerk(
    q0: Sequence[float],
    q1: Sequence[float],
    duration: float | None = None,
    *,
    peak_vel: Sequence[float] | float = 1.0,
    peak_acc: Sequence[float] | float = 4.0,
    rate_hz: float = 100.0,
) -> Trajectory:
    """Rest-to-rest quintic from ``q0`` to ``q1``.

    ``duration`` (s) is used exactly when given. Otherwise the duration is chosen so the
    peak joint speed/acceleration equal ``peak_vel``/``peak_acc`` (nominal timing, not limits).
    """
    q0 = np.asarray(q0, dtype=np.float64)
    q1 = np.asarray(q1, dtype=np.float64)
    T = min_jerk_duration(q0, q1, peak_vel, peak_acc) if duration is None else float(duration)
    if T <= 0:
        raise ValueError("duration must be > 0")
    n = max(2, int(np.ceil(T * rate_hz)) + 1)
    s = np.linspace(0.0, 1.0, n)
    pos = 10 * s**3 - 15 * s**4 + 6 * s**5
    vel = (30 * s**2 - 60 * s**3 + 30 * s**4) / T
    qs = q0 + pos[:, None] * (q1 - q0)
    vs = vel[:, None] * (q1 - q0)
    return Trajectory(s * T, qs, vs)


def retime(
    waypoints: Sequence[Sequence[float]],
    *,
    peak_vel: Sequence[float] | float = 1.0,
    peak_acc: Sequence[float] | float = 4.0,
    speed: float = 1.0,
) -> Trajectory:
    """Time-parametrize a joint path through ``waypoints`` (N, dof).

    Each segment gets the duration of a rest-to-rest trapezoid of the slowest joint at
    ``speed`` x the nominal ``peak_vel``/``peak_acc``; interior velocities are smoothed
    (Catmull-Rom), endpoints rest.
    """
    W = np.asarray(waypoints, dtype=np.float64)
    if W.ndim != 2 or W.shape[0] < 2:
        raise ValueError("retime needs at least two waypoints of shape (N, dof)")
    vmax = np.broadcast_to(np.asarray(peak_vel, dtype=np.float64) * speed, W.shape[1:])
    amax = np.broadcast_to(np.asarray(peak_acc, dtype=np.float64) * speed, W.shape[1:])
    ts = [0.0]
    for a, b in zip(W[:-1], W[1:]):
        d = np.abs(b - a)
        # trapezoid / triangle time per joint
        t_tri = 2 * np.sqrt(d / amax)
        t_trap = d / vmax + vmax / amax
        t = np.where(d * amax <= vmax**2, t_tri, t_trap)
        ts.append(ts[-1] + max(float(np.max(t)), 1e-3))
    return Trajectory(np.array(ts), W)


def cartesian_line(
    chain: Chain,
    q_start: Sequence[float],
    target: Pose,
    *,
    duration: float | None = None,
    lin_speed: float = 0.2,
    ang_speed: float = 1.0,
    rate_hz: float = 50.0,
) -> Trajectory:
    """Straight-line TCP motion (slerped orientation) with min-jerk timing.

    ``duration`` is used exactly when given; otherwise it follows from the nominal peak
    ``lin_speed`` (m/s) and ``ang_speed`` (rad/s). IK is solved at ``rate_hz`` samples, each
    seeded by the previous solution. Raises :class:`IKError` only if a sample has no IK
    solution (the line leaves the reachable workspace).
    """
    q0 = np.asarray(q_start, dtype=np.float64)
    start = chain.fk(q0)
    dp, dr = start.distance(target)
    T = max(_QV * dp / lin_speed, _QV * dr / ang_speed, 0.05) if duration is None else float(duration)
    if T <= 0:
        raise ValueError("duration must be > 0")
    n = max(2, int(np.ceil(T * rate_hz)) + 1)
    s = np.linspace(0.0, 1.0, n)
    sp = 10 * s**3 - 15 * s**4 + 6 * s**5
    qs = [q0]
    for k in range(1, n):
        pose = start.interpolate(target, float(sp[k]))
        r = chain.ik(pose, qs[-1], restarts=0, max_iters=100)
        if not r.success:
            raise IKError(f"Cartesian line leaves the reachable workspace at {100 * sp[k]:.0f}% ({pose})")
        qs.append(r.q)
    return Trajectory(s * T, np.array(qs))
