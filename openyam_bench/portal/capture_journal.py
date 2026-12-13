"""Crash-safe append-only journal of one portal capture session.

The capture loop appends one record per captured frame (measured joints, commanded targets
and every camera image as JPEG) and flushes it to the OS straight away, with an ``fsync``
about once a second. If the service crashes or the host loses power, every record that
reached the disk is still readable, so the session can be rebuilt into LeRobot v3 + MCAP on
the next start (see :mod:`.capture_build`).

Record framing (little endian)::

    b"OYJ1" | u32 payload length | u32 CRC-32 of the payload | payload (msgpack map)

The reader stops cleanly at a partially written last record (the normal state after a crash)
and resynchronises past damaged records (bad magic, impossible length or CRC mismatch) by
scanning for the next magic, so one bad sector costs the frames it holds and nothing more.

Record kinds (``"k"``): ``"h"`` header (first record), ``"f"`` frame, ``"g"`` gap (written
when capture resumes after ticks without fresh data), ``"x"`` end marker (clean finish; its
absence means the session was interrupted).
"""

from __future__ import annotations

import os
import struct
import zlib
from pathlib import Path
from typing import Any, Iterator

import msgpack

__all__ = ["MAGIC", "MAX_RECORD", "JournalWriter", "JournalReader"]

MAGIC = b"OYJ1"
_HDR = struct.Struct("<4sII")
#: upper bound of one record; a larger length field is treated as damage
MAX_RECORD = 64 * 1024 * 1024
_SCAN = 1024 * 1024


class JournalWriter:
    """Append records to a new journal file (never reopens an existing one)."""

    def __init__(self, path: str | os.PathLike):
        self.path = Path(path)
        self._f = open(self.path, "xb")
        self.bytes = 0
        self.records = 0

    def append(self, record: dict[str, Any]) -> int:
        """Write one record and flush it to the OS; returns its size on disk."""
        payload = msgpack.packb(record, use_bin_type=True)
        if len(payload) > MAX_RECORD:
            raise ValueError(f"journal record of {len(payload)} bytes exceeds {MAX_RECORD}")
        data = _HDR.pack(MAGIC, len(payload), zlib.crc32(payload)) + payload
        self._f.write(data)
        self._f.flush()
        self.bytes += len(data)
        self.records += 1
        return len(data)

    def sync(self) -> None:
        """Flush and ``fsync`` (durable against power loss)."""
        if not self._f.closed:
            self._f.flush()
            os.fsync(self._f.fileno())

    def close(self) -> None:
        if not self._f.closed:
            try:
                self.sync()
            finally:
                self._f.close()

    @property
    def closed(self) -> bool:
        return self._f.closed


class JournalReader:
    """Iterate the intact records of a journal; damage statistics are filled in as it reads.

    ``corrupt``: damaged regions skipped (each resync counts once); ``skipped_bytes``: their
    size; ``truncated_bytes``: size of the incomplete record at the end (crash mid-write).
    """

    def __init__(self, path: str | os.PathLike):
        self.path = Path(path)
        self.records = 0
        self.corrupt = 0
        self.skipped_bytes = 0
        self.truncated_bytes = 0
        self.size = 0

    def __iter__(self) -> Iterator[dict[str, Any]]:
        with open(self.path, "rb") as f:
            size = self.size = os.fstat(f.fileno()).st_size
            pos = 0
            while pos < size:
                f.seek(pos)
                hdr = f.read(_HDR.size)
                if len(hdr) < _HDR.size:  # too short for any record
                    if hdr[: len(MAGIC)] == MAGIC[: len(hdr)]:
                        self.truncated_bytes = size - pos  # a header cut short by a crash
                    else:
                        self._skip(pos, size)
                    return
                magic, n, crc = _HDR.unpack(hdr)
                if magic != MAGIC or n > MAX_RECORD:
                    nxt = _find_magic(f, pos + 1, size)
                    if nxt is None:
                        self._skip(pos, size)
                        return
                    pos = self._skip(pos, nxt)
                    continue
                end = pos + _HDR.size + n
                if end > size:
                    nxt = _find_magic(f, pos + 1, size)
                    if nxt is None:  # the last record was cut short: a crash mid-write
                        self.truncated_bytes = size - pos
                        return
                    pos = self._skip(pos, nxt)
                    continue
                payload = f.read(n)
                rec = None
                if zlib.crc32(payload) == crc:
                    try:
                        rec = msgpack.unpackb(payload, raw=False)
                    except Exception:  # noqa: BLE001
                        rec = None
                if not isinstance(rec, dict):
                    nxt = _find_magic(f, pos + 1, size)
                    if nxt is None:
                        self._skip(pos, size)
                        return
                    pos = self._skip(pos, nxt)
                    continue
                self.records += 1
                pos = end
                yield rec

    def _skip(self, pos: int, nxt: int) -> int:
        self.corrupt += 1
        self.skipped_bytes += nxt - pos
        return nxt

    def header(self) -> dict[str, Any] | None:
        """The header record (first intact record of kind ``"h"``), without reading frames."""
        for rec in JournalReader(self.path):
            return rec if rec.get("k") == "h" else None
        return None


def _find_magic(f, start: int, size: int) -> int | None:
    """Offset of the next ``MAGIC`` at or after ``start``, or ``None``."""
    pos = start
    while pos < size:
        f.seek(pos)
        buf = f.read(_SCAN + len(MAGIC) - 1)
        if not buf:
            return None
        i = buf.find(MAGIC)
        if i >= 0:
            return pos + i
        pos += _SCAN
    return None
