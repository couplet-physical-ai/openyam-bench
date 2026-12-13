"""Read the ``action`` column of one episode from a LeRobot v3 dataset (ours or Anvil's)."""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np

__all__ = ["load_actions"]


def load_actions(root: str | Path, episode: int = 0) -> tuple[np.ndarray, float]:
    """``(actions (N, 14), fps)`` for ``episode`` of the dataset at ``root``."""
    import pyarrow.parquet as pq

    root = Path(root)
    info = json.loads((root / "meta" / "info.json").read_text())
    rows = []
    for f in sorted((root / "data").rglob("*.parquet")):
        t = pq.read_table(f, columns=["episode_index", "frame_index", "action"]).to_pydict()
        rows += [(fi, a) for e, fi, a in zip(t["episode_index"], t["frame_index"], t["action"]) if e == episode]
    if not rows:
        raise ValueError(f"episode {episode} not found in {root}")
    rows.sort(key=lambda r: r[0])
    return np.asarray([r[1] for r in rows], dtype=np.float64), float(info["fps"])
