"""Results of one acceptance run: ``results.json`` (machine), ``results.md`` (people), ``trace.json``
(the timeline: phases, checks, process kills, every API request the page made, camera fetches,
console output and the measured state samples)."""

from __future__ import annotations

import json
import os
import threading
import time
from pathlib import Path
from typing import Any

__all__ = ["Recorder", "write_json_atomic"]


def write_json_atomic(path: Path, data: Any) -> None:
    path = Path(path)
    tmp = path.with_name(f".{path.name}.{os.getpid()}.{threading.get_ident()}.tmp")
    tmp.write_text(json.dumps(data, indent=1, default=str, allow_nan=True) + "\n", encoding="utf-8")
    os.replace(tmp, path)


def _md(text: Any, limit: int = 300) -> str:
    s = " ".join(str(text if text is not None else "").split())
    if len(s) > limit:
        s = s[: limit - 1] + "…"
    return s.replace("|", "\\|")


class Recorder:
    def __init__(self, out: Path, meta: dict):
        self.out = Path(out)
        self.meta = dict(meta)
        self.t0 = time.monotonic()
        self.started = time.time()
        self.checks: list[dict] = []
        self.phases: list[dict] = []
        self.events: list[dict] = []
        self.network: list[dict] = []
        self.cameras: list[list] = []  # [t, camera, status, seq]
        self.console: list[dict] = []
        self.kills: list[dict] = []
        self.artifacts: dict[str, list[str]] = {}
        self.phase: str | None = None
        self.finished: float | None = None
        self.verdict: str | None = None

    def now(self) -> float:
        return round(time.monotonic() - self.t0, 3)

    # ------------------------------------------------------------------ timeline
    def event(self, kind: str, **data: Any) -> dict:
        e = {"t": self.now(), "wall": round(time.time(), 3), "phase": self.phase, "kind": kind, **data}
        self.events.append(e)
        return e

    def check(self, name: str, ok: bool, detail: str = "", **data: Any) -> bool:
        c = {"t": self.now(), "phase": self.phase, "name": name, "ok": bool(ok), "detail": str(detail)[:2000], "data": data}
        self.checks.append(c)
        self.events.append({"t": c["t"], "wall": round(time.time(), 3), "phase": self.phase, "kind": "check", "name": name,
                            "ok": bool(ok), "detail": c["detail"][:300]})
        mark = "PASS" if ok else "FAIL"
        print(f"[{c['t']:8.1f}s] {mark} {self.phase or '-'}: {name}" + (f" — {c['detail'][:160]}" if c["detail"] else ""), flush=True)
        return bool(ok)

    def begin_phase(self, name: str) -> dict:
        self.phase = name
        p = {"name": name, "start": self.now(), "end": None, "status": "running", "error": None}
        self.phases.append(p)
        print(f"[{p['start']:8.1f}s] ===== {name}", flush=True)
        self.event("phase-start", name=name)
        return p

    def end_phase(self, p: dict, status: str, error: str | None = None) -> None:
        p.update(end=self.now(), status=status, error=error)
        self.event("phase-end", name=p["name"], status=status, error=error)
        self.phase = None

    def artifact(self, kind: str, path: Path | str) -> None:
        rel = os.path.relpath(str(path), str(self.out))
        self.artifacts.setdefault(kind, []).append(rel)

    # ------------------------------------------------------------------ outcome
    @property
    def failed(self) -> list[dict]:
        return [c for c in self.checks if not c["ok"]]

    def finish(self, verdict: str | None = None) -> str:
        self.finished = time.time()
        if verdict is None:
            bad_phase = any(p["status"] not in ("passed", "skipped") for p in self.phases)
            verdict = "passed" if self.checks and not self.failed and not bad_phase else "failed"
        self.verdict = verdict
        return verdict

    def results(self) -> dict:
        return {
            "meta": self.meta,
            "verdict": self.verdict or "running",
            "started_at": self.started,
            "finished_at": self.finished,
            "duration_s": round((self.finished or time.time()) - self.started, 1),
            "counts": {"checks": len(self.checks), "passed": len(self.checks) - len(self.failed), "failed": len(self.failed)},
            "phases": self.phases,
            "failed": self.failed,
            "checks": self.checks,
            "kills": self.kills,
            "artifacts": self.artifacts,
        }

    def write(self, samples: list[dict] | None = None) -> None:
        self.out.mkdir(parents=True, exist_ok=True)
        write_json_atomic(self.out / "results.json", self.results())
        trace = {"meta": self.meta, "started_at": self.started, "events": self.events, "kills": self.kills,
                 "network": self.network, "camera_fetches": {"columns": ["t", "camera", "status", "seq"], "rows": self.cameras},
                 "console": self.console, "samples": samples or []}
        write_json_atomic(self.out / "trace.json", trace)
        (self.out / "results.md").write_text(self.markdown(), encoding="utf-8")

    def markdown(self) -> str:
        r = self.results()
        m = self.meta
        lines = [
            f"# OpenYAM portal acceptance: {r['verdict'].upper()}",
            "",
            f"- Run: `{m.get('run_id')}`, mode `{m.get('mode')}`{' (CI)' if m.get('ci') else ''}, "
            f"portal {m.get('base_url')}, started {time.strftime('%Y-%m-%d %H:%M:%S %Z', time.localtime(r['started_at']))}, "
            f"{r['duration_s']} s",
            f"- Checks: {r['counts']['passed']} passed, {r['counts']['failed']} failed, {r['counts']['checks']} total",
            f"- Checkout: `{m.get('repo')}` at `{m.get('git_head') or 'unknown'}`",
            "",
            "## Phases",
            "",
            "| Phase | Result | Seconds | Note |",
            "|---|---|---:|---|",
        ]
        for p in r["phases"]:
            secs = "" if p["end"] is None else f"{p['end'] - p['start']:.1f}"
            lines.append(f"| {_md(p['name'])} | {p['status']} | {secs} | {_md(p.get('error') or '')} |")
        if r["failed"]:
            lines += ["", "## Failed checks", "", "| Phase | Check | Detail |", "|---|---|---|"]
            for c in r["failed"]:
                lines.append(f"| {_md(c['phase'])} | {_md(c['name'])} | {_md(c['detail'], 600)} |")
        if r["kills"]:
            lines += ["", "## Processes killed (identity verified first)", "", "| Phase | Target | PID | Parent | Exited | Verified |",
                      "|---|---|---:|---:|---|---|"]
            for k in r["kills"]:
                lines.append(f"| {_md(k.get('phase'))} | {_md(k.get('target'))} | {k.get('pid')} | {k.get('ppid')} | "
                             f"{k.get('exited')} | {_md(k.get('verified'), 200)} |")
        lines += ["", "## All checks", "", "| Phase | Check | Result | Detail |", "|---|---|---|---|"]
        for c in r["checks"]:
            lines.append(f"| {_md(c['phase'])} | {_md(c['name'])} | {'pass' if c['ok'] else 'FAIL'} | {_md(c['detail'])} |")
        if r["artifacts"]:
            lines += ["", "## Artifacts (local files, not published)", ""]
            for kind, paths in r["artifacts"].items():
                lines.append(f"- {kind}:")
                lines += [f"  - `{p}`" for p in paths]
        lines.append("")
        return "\n".join(lines)
