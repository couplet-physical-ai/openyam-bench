"""Rigid-body math: :class:`Pose`, quaternions, rotation matrices.

Conventions (fixed across the whole package, the wire protocol and the docs):

- Units are SI: metres and radians.
- Quaternions are ``(x, y, z, w)`` (ROS / scipy order), always unit norm.
- Euler angles are extrinsic roll-pitch-yaw about fixed X, Y, Z (ROS ``rpy``),
  i.e. ``R = Rz(yaw) @ Ry(pitch) @ Rx(roll)``.
- A pose ``T_a_b`` maps points in frame ``b`` into frame ``a``; compose with ``@``.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Iterable, Sequence

import numpy as np

__all__ = [
    "Pose",
    "quat_to_matrix",
    "matrix_to_quat",
    "rpy_to_matrix",
    "matrix_to_rpy",
    "quat_multiply",
    "quat_slerp",
    "axis_angle_to_matrix",
    "rotation_error",
]


def _arr(x: Iterable[float], n: int) -> np.ndarray:
    a = np.asarray(x, dtype=np.float64).reshape(-1)
    if a.shape != (n,):
        raise ValueError(f"expected {n} values, got shape {a.shape}")
    return a


def quat_to_matrix(q: Sequence[float]) -> np.ndarray:
    """Unit quaternion ``(x, y, z, w)`` to a 3x3 rotation matrix."""
    x, y, z, w = _normalize_quat(_arr(q, 4))
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


def matrix_to_quat(R: np.ndarray) -> np.ndarray:
    """3x3 rotation matrix to a unit quaternion ``(x, y, z, w)`` with ``w >= 0``."""
    R = np.asarray(R, dtype=np.float64)
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0:
        s = np.sqrt(tr + 1.0) * 2
        w = 0.25 * s
        x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s
        z = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    q = _normalize_quat(np.array([x, y, z, w]))
    return -q if q[3] < 0 else q


def rpy_to_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """ROS ``rpy`` (fixed-axis X, then Y, then Z) to a rotation matrix."""
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    return np.array(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ]
    )


def matrix_to_rpy(R: np.ndarray) -> np.ndarray:
    """Rotation matrix to ROS ``rpy`` ``(roll, pitch, yaw)``."""
    R = np.asarray(R, dtype=np.float64)
    sp = -R[2, 0]
    sp = float(np.clip(sp, -1.0, 1.0))
    pitch = np.arcsin(sp)
    if abs(sp) < 1.0 - 1e-9:
        roll = np.arctan2(R[2, 1], R[2, 2])
        yaw = np.arctan2(R[1, 0], R[0, 0])
    else:  # gimbal lock: put everything in yaw
        roll = 0.0
        yaw = np.arctan2(-R[0, 1], R[1, 1])
    return np.array([roll, pitch, yaw])


def axis_angle_to_matrix(axis: Sequence[float], angle: float) -> np.ndarray:
    """Rodrigues' formula. ``axis`` need not be normalized."""
    a = _arr(axis, 3)
    n = np.linalg.norm(a)
    if n < 1e-12:
        return np.eye(3)
    a = a / n
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + np.sin(angle) * K + (1 - np.cos(angle)) * (K @ K)


def quat_multiply(a: Sequence[float], b: Sequence[float]) -> np.ndarray:
    """Hamilton product ``a * b`` of ``(x, y, z, w)`` quaternions."""
    ax, ay, az, aw = _arr(a, 4)
    bx, by, bz, bw = _arr(b, 4)
    return np.array(
        [
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz,
        ]
    )


def quat_slerp(a: Sequence[float], b: Sequence[float], t: float) -> np.ndarray:
    """Spherical linear interpolation, shortest path, ``t`` in ``[0, 1]``."""
    qa = _normalize_quat(_arr(a, 4))
    qb = _normalize_quat(_arr(b, 4))
    d = float(np.dot(qa, qb))
    if d < 0:
        qb, d = -qb, -d
    if d > 0.9995:
        return _normalize_quat(qa + t * (qb - qa))
    th = np.arccos(d)
    return (np.sin((1 - t) * th) * qa + np.sin(t * th) * qb) / np.sin(th)


def rotation_error(R_current: np.ndarray, R_target: np.ndarray) -> np.ndarray:
    """Axis-angle vector (3,) rotating ``R_current`` onto ``R_target``, in the base frame."""
    Re = np.asarray(R_target) @ np.asarray(R_current).T
    cos = np.clip((np.trace(Re) - 1) / 2, -1.0, 1.0)
    angle = np.arccos(cos)
    if angle < 1e-9:
        return np.zeros(3)
    if np.pi - angle < 1e-6:
        # 180 deg: axis from the diagonal
        axis = np.sqrt(np.maximum((np.diag(Re) + 1) / 2, 0))
        # fix signs from off-diagonals
        if Re[0, 1] < 0:
            axis[1] = -axis[1]
        if Re[0, 2] < 0:
            axis[2] = -axis[2]
        return axis / max(np.linalg.norm(axis), 1e-12) * angle
    v = np.array([Re[2, 1] - Re[1, 2], Re[0, 2] - Re[2, 0], Re[1, 0] - Re[0, 1]])
    return v / (2 * np.sin(angle)) * angle


def _normalize_quat(q: np.ndarray) -> np.ndarray:
    n = np.linalg.norm(q)
    if n < 1e-12:
        raise ValueError("zero-norm quaternion")
    return q / n


@dataclass(frozen=True, eq=False)
class Pose:
    """A rigid transform: ``position`` (m) and ``quat`` ``(x, y, z, w)``.

    >>> p = Pose.from_xyz_rpy(0.3, 0.0, 0.2, pitch=np.pi / 2)
    >>> (p @ p.inverse()).is_close(Pose.identity())
    True
    """

    position: np.ndarray
    quat: np.ndarray

    def __init__(self, position: Sequence[float] = (0.0, 0.0, 0.0), quat: Sequence[float] = (0.0, 0.0, 0.0, 1.0)):
        object.__setattr__(self, "position", _arr(position, 3))
        object.__setattr__(self, "quat", _normalize_quat(_arr(quat, 4)))

    # constructors -----------------------------------------------------------------
    @classmethod
    def identity(cls) -> "Pose":
        return cls()

    @classmethod
    def from_xyz_rpy(cls, x: float = 0.0, y: float = 0.0, z: float = 0.0, roll: float = 0.0, pitch: float = 0.0, yaw: float = 0.0) -> "Pose":
        """Position plus ROS roll/pitch/yaw (radians)."""
        return cls((x, y, z), matrix_to_quat(rpy_to_matrix(roll, pitch, yaw)))

    @classmethod
    def from_matrix(cls, T: np.ndarray) -> "Pose":
        """From a 4x4 homogeneous transform."""
        T = np.asarray(T, dtype=np.float64)
        return cls(T[:3, 3], matrix_to_quat(T[:3, :3]))

    @classmethod
    def from_list(cls, v: Sequence[float]) -> "Pose":
        """From ``[x, y, z, qx, qy, qz, qw]`` (the wire format)."""
        v = list(v)
        if len(v) != 7:
            raise ValueError("a pose list has 7 values: x y z qx qy qz qw")
        return cls(v[:3], v[3:])

    # views --------------------------------------------------------------------------
    @property
    def matrix(self) -> np.ndarray:
        """4x4 homogeneous transform."""
        T = np.eye(4)
        T[:3, :3] = quat_to_matrix(self.quat)
        T[:3, 3] = self.position
        return T

    @property
    def rotation(self) -> np.ndarray:
        """3x3 rotation matrix."""
        return quat_to_matrix(self.quat)

    @property
    def rpy(self) -> np.ndarray:
        """ROS ``(roll, pitch, yaw)`` in radians."""
        return matrix_to_rpy(self.rotation)

    @property
    def x(self) -> float:
        return float(self.position[0])

    @property
    def y(self) -> float:
        return float(self.position[1])

    @property
    def z(self) -> float:
        return float(self.position[2])

    def to_list(self) -> list[float]:
        """``[x, y, z, qx, qy, qz, qw]`` (the wire format)."""
        return [*map(float, self.position), *map(float, self.quat)]

    # algebra ------------------------------------------------------------------------
    def __matmul__(self, other: "Pose") -> "Pose":
        if not isinstance(other, Pose):
            return NotImplemented
        R = self.rotation
        return Pose(self.position + R @ other.position, matrix_to_quat(R @ other.rotation))

    def inverse(self) -> "Pose":
        Rt = self.rotation.T
        return Pose(-Rt @ self.position, matrix_to_quat(Rt))

    def apply(self, points: np.ndarray) -> np.ndarray:
        """Transform point(s) of shape (3,) or (N, 3)."""
        p = np.asarray(points, dtype=np.float64)
        return p @ self.rotation.T + self.position

    def translated(self, dx: float = 0.0, dy: float = 0.0, dz: float = 0.0, *, local: bool = False) -> "Pose":
        """Shift the position. ``local=True`` moves along the pose's own axes."""
        d = np.array([dx, dy, dz], dtype=np.float64)
        if local:
            d = self.rotation @ d
        return Pose(self.position + d, self.quat)

    def rotated(self, roll: float = 0.0, pitch: float = 0.0, yaw: float = 0.0, *, local: bool = True) -> "Pose":
        """Rotate in place by an rpy increment (about the pose's own axes by default)."""
        dR = rpy_to_matrix(roll, pitch, yaw)
        R = self.rotation @ dR if local else dR @ self.rotation
        return Pose(self.position, matrix_to_quat(R))

    def with_position(self, x: float | None = None, y: float | None = None, z: float | None = None) -> "Pose":
        p = self.position.copy()
        for i, v in enumerate((x, y, z)):
            if v is not None:
                p[i] = v
        return Pose(p, self.quat)

    def interpolate(self, other: "Pose", t: float) -> "Pose":
        """Linear in position, slerp in rotation."""
        return Pose(self.position + t * (other.position - self.position), quat_slerp(self.quat, other.quat, t))

    def distance(self, other: "Pose") -> tuple[float, float]:
        """``(translation m, rotation rad)`` between two poses."""
        dp = float(np.linalg.norm(self.position - other.position))
        d = abs(float(np.dot(self.quat, other.quat)))
        return dp, float(2 * np.arccos(min(1.0, d)))

    def is_close(self, other: "Pose", tol_m: float = 1e-6, tol_rad: float = 1e-6) -> bool:
        dp, dr = self.distance(other)
        return dp <= tol_m and dr <= tol_rad

    def __repr__(self) -> str:
        r, p, y = self.rpy
        return (
            f"Pose(xyz=[{self.x:+.4f}, {self.y:+.4f}, {self.z:+.4f}] m, "
            f"rpy=[{np.degrees(r):+.1f}, {np.degrees(p):+.1f}, {np.degrees(y):+.1f}] deg)"
        )
