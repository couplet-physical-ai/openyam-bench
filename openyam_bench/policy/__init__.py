"""Policies on the bench: the :class:`Policy` protocol, :class:`PolicyRunner`, LeRobot checkpoints."""

from __future__ import annotations

import importlib
from pathlib import Path

from .runner import Policy, PolicyRunner, RunStats

__all__ = ["Policy", "PolicyRunner", "RunStats", "load_policy", "LeRobotPolicy"]


def __getattr__(name: str):
    if name == "LeRobotPolicy":
        from .lerobot_policy import LeRobotPolicy

        return LeRobotPolicy
    raise AttributeError(name)


def load_policy(spec: str, *, device: str = "cuda", task: str | None = None, **kwargs) -> Policy:
    """``spec`` is a LeRobot checkpoint directory, or ``"package.module:Name"`` where ``Name`` is a
    Policy class/factory (called with ``**kwargs``) or a ready Policy instance."""
    if ":" in spec and not Path(spec).exists():
        mod, _, attr = spec.partition(":")
        obj = getattr(importlib.import_module(mod), attr)
        is_factory = isinstance(obj, type) or (callable(obj) and not hasattr(obj, "select_action"))
        pol = obj(**kwargs) if is_factory else obj
        if not isinstance(pol, Policy):
            raise TypeError(f"{spec} does not implement reset() + select_action(obs)")
        return pol
    from .lerobot_policy import LeRobotPolicy

    return LeRobotPolicy(spec, device=device, task=task)
