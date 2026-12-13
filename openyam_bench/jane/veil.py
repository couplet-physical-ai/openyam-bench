"""The Veil on the portal: what Jane's language model is sent never says the bench is simulated, never carries a
file path and never names the lineage machinery, as jane-hegemon AGENTS.md requires of every Jane-facing byte.

Port of jane-hegemon ``veil/core.py`` (origin/main blob 54fa09e1): the same forbidden vocabulary (pinned copy
``portal-assets/jane/notes/veil-vocabulary.txt``, blob ddd1780b, matched case-insensitively per line), the same known
leak scrubs and leak keys, and the same fail-closed rule: a message that still lints after scrubbing is NOT sent
(the fast layer's answer stands and the evidence records which words stopped it).

Only Jane-facing text passes here. The operator's UI and the job evidence keep their honest labels (simulated
backend, MuJoCo, mock, file names): they are never sent to the model.
"""

from __future__ import annotations

import re
from functools import lru_cache
from pathlib import Path

from . import assets as A

VOCAB_FILE = "veil-vocabulary.txt"

# veil/core.py known-leak scrubs and keys
_WITHHELD_PREFIX = re.compile(r"withheld:[\w.\-]+:\s*", re.IGNORECASE)
_THERMAL = re.compile(r"heating:\s*thermal model x[\d.]+\s*\([^)]*\)", re.IGNORECASE)
_TIME_SCALE = re.compile(r"\(?\s*1 s = [\d.]+ min\s*\)?", re.IGNORECASE)
LEAK_KEYS = frozenset({"withheld_branch", "withheld", "withheld_fired", "sim_t", "sim_s", "seed", "condition",
                       "success_referee", "success_referee_strict", "failure_mode_referee", "chaos", "suite",
                       "family", "pool", "round", "dir", "dev"})
# portal additions: file paths and the portal's own bookkeeping words never reach Jane either
_PATH = re.compile(r"(?<![\w.])(?:~|\.{1,2})?/(?:[\w.\-]+/)+[\w.\-]*")
_PORTAL_WORDS = re.compile(r"\b(?:mock|preview|champion|jhlib_\w+|openyam_bench|portal-assets)\b", re.IGNORECASE)
_SPACES = re.compile(r"[ \t]{2,}")


@lru_cache(maxsize=4)
def patterns(path: str | None = None) -> tuple[re.Pattern, ...]:
    p = Path(path) if path else A.assets_root() / A.NOTES_DIR / VOCAB_FILE
    out = []
    for line in p.read_text().splitlines():
        s = line.strip()
        if s and not s.startswith("#"):
            out.append(re.compile(s, re.IGNORECASE))
    out.append(_PORTAL_WORDS)
    return tuple(out)


def lint(text: str) -> list[str]:
    """Every forbidden word in ``text`` (lowercased, sorted, unique); a file path counts as one."""
    hits = set()
    for p in patterns():
        hits.update(m.group(0).lower() for m in p.finditer(text or ""))
    if _PATH.search(text or ""):
        hits.add("<path>")
    return sorted(hits)


def scrub_text(s: str) -> str:
    """veil/core.py scrub_text, plus file paths replaced by their last name."""
    if not s:
        return s
    s = _WITHHELD_PREFIX.sub("", s)
    s = _THERMAL.sub("heating", s)
    s = _TIME_SCALE.sub("", s)
    s = _PATH.sub(lambda m: m.group(0).rstrip("/").rsplit("/", 1)[-1], s)
    return _SPACES.sub(" ", s)


def scrub_obj(obj, drop_keys: frozenset = LEAK_KEYS):
    if isinstance(obj, dict):
        return {k: scrub_obj(v, drop_keys) for k, v in obj.items() if k not in drop_keys}
    if isinstance(obj, (list, tuple)):
        return [scrub_obj(v, drop_keys) for v in obj]
    if isinstance(obj, str):
        return scrub_text(obj)
    return obj


class VeilError(RuntimeError):
    """A Jane-facing message would carry forbidden words (fail closed: it is not sent)."""

    def __init__(self, words: list[str], where: str):
        super().__init__(f"veil: {len(words)} forbidden word(s) in {where}: {', '.join(words)}"[:300])
        self.words = words


def ensure_clean(text: str, where: str = "message") -> str:
    hits = lint(text)
    if hits:
        raise VeilError(hits, where)
    return text
