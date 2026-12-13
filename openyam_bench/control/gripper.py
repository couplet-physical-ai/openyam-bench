"""Anvil's gripper law, shared by the Isaac backend and any custom controller (the pour demo).

One DM4310 drives both fingers through a rack and pinion (``m_per_rad`` = 0.0174949 m/rad,
specs ``gripper.pinion_effective_radius``). Anvil runs it in MIT mode with tiny gains
(kp 0.1 N*m/rad, kd 0.04 N*m*s/rad, "by design") toward the commanded ``finger_joint1``
position, and closes with ``gripper_feedforward_torque`` (default 0.8 N*m) that "ramps down
within ``gripper_error_threshold``" (default 3 mm) (docs.anvil.bot, controlling the customizable
gripper). Seen on ``finger_joint1`` (metres) the gains are ``kp / m_per_rad**2`` (326.7 N/m),
``kd / m_per_rad**2`` (130.7 N*s/m) and the feed-forward is ``torque / m_per_rad`` (45.7 N).
"""

from __future__ import annotations

__all__ = ["finger_gains", "gripper_feedforward", "gripper_force"]


def finger_gains(kp_motor: float, kd_motor: float, m_per_rad: float) -> tuple[float, float]:
    """Motor MIT gains (N*m/rad, N*m*s/rad) -> ``finger_joint1`` gains (N/m, N*s/m)."""
    return kp_motor / m_per_rad**2, kd_motor / m_per_rad**2


def gripper_feedforward(q: float, target: float, torque: float, force_per_torque: float, threshold: float) -> float:
    """Anvil's closing feed-forward on ``finger_joint1`` in N (negative = closing).

    Full ``torque * force_per_torque`` (0.8 N*m -> -45.7 N) while the finger is more than
    ``threshold`` open of a closing target (an object, or the squeeze target -0.003, holds it
    off), ramping down linearly inside the threshold; zero when opening or at the target.
    """
    err = q - target
    if err <= 0.0:
        return 0.0
    if threshold <= 0.0:
        return -torque * force_per_torque
    return -torque * force_per_torque * min(1.0, err / threshold)


def gripper_force(q: float, dq: float, target: float, torque: float, *, kp: float, kd: float, force_per_torque: float, threshold: float) -> float:
    """Total generalized force on ``finger_joint1`` (N): PD toward ``target`` plus the closing feed-forward."""
    return kp * (target - q) - kd * dq + gripper_feedforward(q, target, torque, force_per_torque, threshold)
