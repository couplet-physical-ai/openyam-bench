"""Operator portal for the OpenYAM bench: a local web app around the SDK.

``python -m openyam_bench.portal --mode mock|mujoco|anvil`` serves a single-worker FastAPI app
(:func:`create_app`) that orchestrates the supervised runtime, capture, Jane and the doctor.
Physical controls (arming, the controls lease, stop, jog, home, gripper and Jane task
dispatch) live only in :mod:`openyam_bench.portal.controls`.

This package ``__init__`` deliberately imports nothing heavy: the runtime and capture
modules (and their worker processes) import from it without pulling in FastAPI.
"""

from __future__ import annotations

from typing import Any

__all__ = ["create_app", "PortalConfig"]


def __getattr__(name: str) -> Any:
    if name in __all__:
        from . import app

        return getattr(app, name)
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
