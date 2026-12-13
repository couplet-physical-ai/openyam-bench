"""Operator-visible event log for the portal (``/api/state`` ``events``, newest last).

Messages are plain operator text. Never put credentials, keys, tokens or cookie values in
an event: events are shown in the UI and mirrored to the service log.
"""

from __future__ import annotations

import logging
import threading
import time
from collections import deque
from typing import Callable

__all__ = ["EventLog"]

log = logging.getLogger("openyam_bench.portal.events")


class EventLog:
    """Thread-safe ring buffer of ``{"at": unix_seconds, "message": str}``."""

    def __init__(self, maxlen: int = 200, *, wall: Callable[[], float] = time.time):
        self._items: deque[dict] = deque(maxlen=maxlen)
        self._lock = threading.Lock()
        self._wall = wall

    def add(self, message: str, *, level: int = logging.INFO) -> dict:
        text = " ".join(str(message).split())[:1000]
        item = {"at": float(self._wall()), "message": text}
        with self._lock:
            self._items.append(item)
        log.log(level, "%s", text)
        return item

    def list(self, limit: int | None = None) -> list[dict]:
        with self._lock:
            items = list(self._items)
        if limit is not None:
            items = items[-limit:]
        return [dict(i) for i in items]

    def __len__(self) -> int:
        with self._lock:
            return len(self._items)
