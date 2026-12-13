"""The acceptance scenario: one portal, one operator page, every check measured against ``/api/state``.

Phases (in order; a failed phase records its failures and the run moves on, except where noted):

1. ``boot``           start the portal on a fresh loopback port with a fresh root (fatal on failure)
2. ``connected``      the page shows the bench connected, simulated, disarmed (fatal on failure)
3. ``cameras``        all three camera streams advance in the page (fetched seq, img changes, sizes)
4. ``controls``       Arm (checklist), lease heartbeat, jog, home, gripper, Stop mid-motion, Reset
5. ``chat``           Jane chat answers; a motion request in chat moves nothing
6. ``record-jane``    start recording; Jane runs the pinned task; measured motion + evidence
7. ``camera-faults``  SIGKILL one camera worker, then all three; survivors, gaps, recovery
8. ``backend-fault``  SIGKILL the backend worker while armed; disconnect, disarm, recovery, no replay
9. ``reload``         jog then reload: single execution, server data persists, no replay
10. ``offline``       page offline while armed: lease loss disarms, recovery, no queued command sent
11. ``record-export`` stop recording, export from the UI, decode MCAP + LeRobot parquet + videos
12. ``portal-restart`` SIGKILL the portal mid-recording, workers die with it, restart, recovery
13. ``viewports``     clean screenshots on tablet and mobile
"""

from __future__ import annotations

import json
import os
import re
import time
from pathlib import Path
from collections.abc import Callable
from typing import Any

import acc_api as A
import acc_datasets as D
import acc_procs as P
import acc_ui as U

MOTION_POST = re.compile(r"/api/(controls/(jog|home|gripper)|jane/run)$")
CAMERA_GET = re.compile(r"/api/cameras/([A-Za-z0-9_]+)\.jpg")
HOLD_TOL = 0.003       # rad: "did not move" while nothing was commanded
JOG_TOL_FRAC = 0.15    # measured jog step within 15 % of the commanded delta
HOME_TOL = 0.01        # rad
GRIP_TOL = 0.003       # m
JANE_MIN_MOTION = 0.05  # rad: a supervised reach must visibly move the arm
JANE_RETURN_TOL = 0.02  # rad: and bring it back to where it started

TIMEOUTS = {
    "mock": dict(boot=90, connect=60, cam_live=30, recover=60, cam_recover=30, settle=15, jane=240, save=240, ui=20,
                 chat=120, restart=120),
    "mujoco": dict(boot=240, connect=240, cam_live=90, recover=240, cam_recover=90, settle=30, jane=480, save=480, ui=40,
                   chat=120, restart=300),
}
TABLET = dict(viewport={"width": 834, "height": 1194}, device_scale_factor=2, is_mobile=True, has_touch=True)
MOBILE = dict(viewport={"width": 390, "height": 844}, device_scale_factor=3, is_mobile=True, has_touch=True)


def _frames(s: dict) -> int:
    return int((s.get("session") or {}).get("frames") or 0)


def _norm(text: str) -> str:
    return " ".join(re.sub(r"[^a-z0-9.]+", " ", str(text).lower()).split())


def _says_success(text: str) -> bool:
    t = text.lower()
    return "succeeded" in t or "success" in t


class PhaseSkip(Exception):
    """A phase cannot run because an earlier one did not leave what it needs."""


class NetLog:
    """Every API request the page makes (camera fetches compactly), with monotonic times."""

    def __init__(self, rec, t0: float):
        self.rec = rec
        self.t0 = t0
        self.posts: list[dict] = []
        self._open: dict[Any, dict] = {}
        self.page_errors: list[dict] = []

    def now(self) -> float:
        return round(time.monotonic() - self.t0, 3)

    def attach(self, page) -> None:
        page.on("request", self._on_request)
        page.on("response", self._on_response)
        page.on("requestfailed", self._on_failed)
        page.on("pageerror", self._on_pageerror)
        page.on("console", self._on_console)

    @staticmethod
    def _path(url: str) -> str:
        m = re.match(r"https?://[^/]+(/[^?#]*)", url)
        return m.group(1) if m else url

    def _on_request(self, req) -> None:
        path = self._path(req.url)
        if not path.startswith("/api/") or CAMERA_GET.search(path):
            return
        e = {"t": self.now(), "wall": round(time.time(), 3), "method": req.method, "path": path, "status": None}
        if req.method == "POST" and path != "/api/login":
            try:
                e["body"] = req.post_data_json
            except Exception:  # noqa: BLE001
                e["body"] = None
        if req.method == "POST":
            self.posts.append(e)
        if path != "/api/state":  # the poll would drown the log; the sampler keeps state anyway
            self.rec.network.append(e)
        self._open[req] = e

    def _on_response(self, resp) -> None:
        path = self._path(resp.url)
        m = CAMERA_GET.search(path)
        if m:
            try:
                seq = resp.headers.get("x-camera-seq")
            except Exception:  # noqa: BLE001
                seq = None
            self.rec.cameras.append([self.now(), m.group(1), resp.status, int(seq) if seq and seq.isdigit() else None])
            return
        e = self._open.pop(resp.request, None)
        if e is not None:
            e["status"] = resp.status
            e["t_done"] = self.now()

    def _on_failed(self, req) -> None:
        path = self._path(req.url)
        m = CAMERA_GET.search(path)
        if m:
            self.rec.cameras.append([self.now(), m.group(1), 0, None])
            return
        e = self._open.pop(req, None)
        if e is not None:
            e["status"] = 0
            e["failed"] = str(req.failure or "failed")[:200]
            e["t_done"] = self.now()

    def _on_pageerror(self, err) -> None:
        e = {"t": self.now(), "kind": "pageerror", "text": str(err)[:1000]}
        self.page_errors.append(e)
        self.rec.console.append(e)

    def _on_console(self, msg) -> None:
        if msg.type in ("error", "warning"):
            self.rec.console.append({"t": self.now(), "kind": msg.type, "text": msg.text[:1000]})

    def motion_posts(self, since: float, until: float | None = None) -> list[dict]:
        return [p for p in self.posts if MOTION_POST.search(p["path"]) and p["t"] >= since and (until is None or p["t"] <= until)]

    def camera_rows(self, since: float, until: float | None = None) -> list[list]:
        return [r for r in self.rec.cameras if r[0] >= since and (until is None or r[0] <= until)]


class Scenario:
    def __init__(self, *, args, rec, portal: P.Portal, out: Path, repo: Path, run_id: str):
        self.args = args
        self.rec = rec
        self.portal = portal
        self.out = out
        self.repo = repo
        self.run_id = run_id
        self.mode = args.mode
        scale = float(args.timeout_scale)
        self.T = {k: v * scale for k, v in TIMEOUTS[self.mode].items()}
        self.api = A.Api(portal.base_url)
        self.sampler = A.Sampler(self.api, hz=10.0)
        self.sampler.t0 = rec.t0  # one clock for samples, checks, network and kills
        self.net = NetLog(rec, rec.t0)
        self.shots = out / "screenshots"
        self.fail_dir = out / "failures"
        self.pw = self.browser = self.context = self.page = None
        self.shot_n = 0
        self.state: dict[str, Any] = {}  # facts handed from phase to phase
        self.home = self._home_pose()

    # ================================================================== plumbing
    def _home_pose(self) -> dict:
        try:
            from openyam_bench.description import default_description

            d = default_description(self.mode)
            return {s: {"q": [float(v) for v in d.arms[s].home], "g": float(d.arms[s].home_gripper)} for s in ("left", "right")}
        except Exception:  # noqa: BLE001
            return {}

    def pump(self, seconds: float) -> None:
        if self.page is not None:
            self.page.wait_for_timeout(max(1, int(seconds * 1000)))
        else:
            time.sleep(seconds)

    def dwell(self) -> None:
        """Hold the frame for a readable capture plate (``--capture``); nothing otherwise."""
        if self.args.capture and self.args.dwell > 0:
            self.pump(self.args.dwell)

    def check(self, name: str, ok: bool, detail: str = "", **data) -> bool:
        return self.rec.check(name, ok, detail, **data)

    def require(self, name: str, ok: bool, detail: str = "", **data) -> None:
        if not self.check(name, ok, detail, **data):
            raise AssertionError(f"{name}: {detail}")

    def wait(self, pred: Callable[[dict], bool], timeout: float, what: str, after: float | None = None) -> dict:
        return self.sampler.wait(pred, timeout, what, self.pump, after=after)

    def latest(self) -> dict:
        s = self.sampler.latest_ok()
        if s is None:
            raise AssertionError("no /api/state answer yet")
        return s

    def wait_ui(self, fn: Callable[[], Any], timeout: float, what: str, every: float = 0.2) -> Any:
        deadline = time.monotonic() + timeout
        last: Any = None
        while True:
            try:
                last = fn()
            except Exception as e:  # noqa: BLE001 - a page mid-navigation
                last = None
                err = f"{type(e).__name__}: {e}"
            else:
                err = ""
            if last:
                return last
            if time.monotonic() >= deadline:
                raise A.WaitTimeout(f"timed out after {timeout:.0f} s waiting for the page to show {what}"
                                    + (f" (last error: {err[:200]})" if err else ""))
            self.pump(every)

    def probe_click(self, selector: str) -> str:
        """Press a control that must NOT cause motion now: 'absent', 'disabled', 'clicked' or 'click-failed'."""
        loc = self.page.locator(selector).first
        try:
            if not loc.count() or not loc.is_visible():
                return "absent"
            if loc.is_disabled(timeout=2000):
                return "disabled"
            loc.click(timeout=2000)
            return "clicked"
        except Exception:  # noqa: BLE001
            return "click-failed"

    def shot(self, slug: str, page=None, full_page: bool = False, prefix: str = "desktop") -> Path | None:
        page = page or self.page
        self.shots.mkdir(parents=True, exist_ok=True)
        self.shot_n += 1
        path = self.shots / f"{prefix}-{self.shot_n:02d}-{slug}.png"
        try:
            page.screenshot(path=str(path), full_page=full_page, animations="disabled", caret="hide", timeout=15000)
        except Exception as e:  # noqa: BLE001
            self.rec.event("screenshot-failed", path=str(path), error=str(e)[:300])
            return None
        self.rec.artifact("screenshots", path)
        return path

    def fail_shot(self, slug: str) -> None:
        if self.page is None:
            return
        self.fail_dir.mkdir(parents=True, exist_ok=True)
        path = self.fail_dir / f"{self.rec.now():07.1f}-{slug}.png"
        try:
            self.page.screenshot(path=str(path), timeout=10000)
            self.rec.artifact("failure screenshots", path)
        except Exception:  # noqa: BLE001
            pass

    # ------------------------------------------------------------------ measured state helpers
    def q(self, s: dict, side: str) -> list[float]:
        v = (s.get("q") or {}).get(side)
        if not v:
            raise AssertionError(f"no measured joints for the {side} arm in the state sample at t={s.get('t')}")
        return v

    def settle(self, timeout: float | None = None, what: str = "the arms to settle") -> dict:
        """Both arms connected, not in a trajectory and still (|dq| < 0.02) for 3 samples running."""
        run = {"n": 0}

        def still(s: dict) -> bool:
            ok = s.get("connected") and all(m != "trajectory" for m in (s.get("arm_mode") or {}).values()) and all(
                max(abs(x) for x in (dq or [0.0])) < 0.02 for dq in (s.get("dq") or {}).values())
            run["n"] = run["n"] + 1 if ok else 0
            return run["n"] >= 3

        return self.wait(still, timeout or self.T["settle"], what)

    @staticmethod
    def if_shown(value: Any, pred: Callable[[Any], bool]) -> Any:
        """``value`` when ``pred(value)`` holds, else None (for wait_ui)."""
        return value if value and pred(value) else None

    def recording_shown(self, sid: str | None) -> str | None:
        """The record chip says recording (ui-notes: data-state ``recording``), else None."""
        state = U.read_attr(self.page, U.RECORD_STATE, "data-state")
        text = self.text(U.RECORD_STATE)
        if state == "recording" or (not state and ("recording" in text.lower() or bool(sid and sid in text))):
            return f"{state}: {text}"
        return None

    def job_success_shown(self) -> str | None:
        status = U.read_attr(self.page, U.JANE_JOB, "data-status")
        text = self.text(U.JANE_JOB)
        if status == "succeeded" or (not status and _says_success(text)):
            return f"{status}: {text[:160]}"
        return None

    def text(self, testid: str) -> str:
        return self.page.locator(U.tid(testid)).first.inner_text(timeout=5000)

    def armed_ui(self) -> bool:
        """The page says armed (by this page or another one)."""
        return U.armed_from(U.read_arm_chip(self.page))

    def armed_here_ui(self) -> bool:
        return U.armed_here_from(U.read_arm_chip(self.page))

    def connected_ui(self) -> bool:
        return U.connected_from(U.read_connection(self.page))

    def arm(self, why: str) -> dict:
        """Arm through the UI: Arm, tick the physical checklist, confirm. Returns the armed sample."""
        s = self.latest()
        if s.get("armed") and self.armed_here_ui():
            return s
        t = self.sampler.now()
        U.click_testid(self.page, U.ARM)
        dlg = self.page.locator(U.tid(U.ARM_DIALOG))
        try:
            dlg.wait_for(state="visible", timeout=4000)
            boxes = dlg.locator('input[type="checkbox"]')
            n = boxes.count()
            for i in range(n):
                b = boxes.nth(i)
                if b.is_visible() and not b.is_checked():
                    b.check(timeout=3000)
            self.rec.event("arm-checklist", items=n)
            self.dwell()
            self.page.locator(U.tid(U.ARM_CONFIRM)).click(timeout=5000)
        except Exception as e:  # noqa: BLE001 - no dialog: the click may arm directly
            self.rec.event("arm-dialog", note=f"no checklist dialog: {type(e).__name__}")
        armed = self.wait(lambda s: s["armed"], 10, f"the bench to be armed ({why})", after=t)
        self.wait_ui(self.armed_here_ui, 5, f"armed by this page ({why})")
        self.dwell()
        return armed

    def set_step(self, deg: float) -> float | None:
        opts = U.step_options(self.page)
        o = U.pick_step(opts, deg)
        if o is None:
            self.rec.event("jog-step", note="no step selector option found", options=opts)
            return None
        self.page.select_option(U.tid(U.JOG_STEP), value=o["value"])
        self.rec.event("jog-step", chosen=o)
        return deg

    def jog(self, side: str, joint: int, plus: bool = True, settle: bool = True) -> dict:
        """One UI jog press; returns {delta, status, before, after, moved}. Measures the result."""
        sel = U.jog_selector(side, joint, plus)
        before = self.settle() if settle else self.latest()
        t = self.sampler.now()
        with self.page.expect_request(lambda r: r.method == "POST" and r.url.endswith("/api/controls/jog"), timeout=8000) as rq:
            self.page.locator(sel).first.click(timeout=5000)
        req = rq.value
        body = req.post_data_json or {}
        resp = req.response()
        status = resp.status if resp is not None else 0
        t_done = self.sampler.now()
        out = {"delta": body.get("delta"), "status": status, "request_id": body.get("request_id"), "client": body.get("client"),
               "before": before, "t": t, "side": side, "joint": joint}
        if status == 200 and settle:
            self.wait(lambda s: s["t"] > t_done + 0.25, 5, "a state sample after the jog")
            out["after"] = self.settle()
            out["moved"] = [a - b for a, b in zip(self.q(out["after"], side), self.q(before, side))]
        self.dwell()
        return out

    def check_jog(self, j: dict, label: str) -> bool:
        d = j.get("delta")
        if not self.check(f"{label}: request accepted", j["status"] == 200 and isinstance(d, (int, float)),
                          f"HTTP {j['status']}, body delta {d}"):
            return False
        mv = j["moved"]
        k = j["joint"] - 1
        err = abs(mv[k] - d)
        others = max(abs(x) for i, x in enumerate(mv) if i != k)
        other_side = "right" if j["side"] == "left" else "left"
        o = A.max_dev(self.q(j["after"], other_side), self.q(j["before"], other_side))
        return self.check(f"{label}: measured joint step", err <= max(JOG_TOL_FRAC * abs(d), 0.003) and others < HOLD_TOL and o < HOLD_TOL,
                          f"commanded {d:+.4f} rad on {j['side']} joint{j['joint']}, measured {mv[k]:+.4f} (err {err:.4f}); "
                          f"other joints max {others:.4f}, other arm max {o:.4f}", moved=mv, delta=d)

    def no_motion_window(self, t0: float, t1: float, label: str, sides=("left", "right")) -> bool:
        ss = [s for s in self.sampler.between(t0, t1) if s.get("ok") and s.get("connected") and s.get("q")]
        if len(ss) < 2:
            return self.check(label, False, f"only {len(ss)} connected samples between {t0:.1f} and {t1:.1f} s")
        dev = max(A.max_dev(self.q(s, side), self.q(ss[0], side)) for s in ss for side in sides)
        traj = sum(1 for s in ss for m in (s.get("arm_mode") or {}).values() if m == "trajectory")
        return self.check(label, dev < HOLD_TOL and traj == 0,
                          f"max joint change {dev:.5f} rad over {t1 - t0:.1f} s ({len(ss)} samples), trajectory samples {traj}")

    # ------------------------------------------------------------------ workers
    def workers(self) -> dict:
        wj = P.read_workers_json(self.portal.root)
        if wj is None:
            raise AssertionError(f"{self.portal.root}/workers.json is missing or unreadable")
        return wj

    def verify_worker(self, pid: int | None, role: str) -> P.ProcInfo:
        if not isinstance(pid, int):
            raise P.IdentityError(f"workers.json has no live {role} pid ({pid!r})")
        return P.check_worker(P.read_proc(pid), role=role, portal_pid=self.portal.pid, run_id=self.run_id, root=self.portal.root)

    def kill_worker(self, role: str, camera: str | None = None) -> dict:
        wj = self.workers()
        pid = wj.get("backend") if role == "backend" else (wj.get("cameras") or {}).get(camera)
        target = "backend worker" if role == "backend" else f"camera worker {camera}"
        self.require(f"workers.json names our portal ({target})", wj.get("portal") == self.portal.pid,
                     f"workers.json portal={wj.get('portal')}, our portal pid={self.portal.pid}")
        try:
            res = P.sigkill_verified(pid, lambda info: P.check_worker(info, role=role, portal_pid=self.portal.pid,
                                                                     run_id=self.run_id, root=self.portal.root))
        except P.IdentityError as e:
            self.require(f"{target} identity verified before SIGKILL", False, str(e), pid=pid)
            raise
        res.update(target=target, phase=self.rec.phase, t=self.rec.now(), camera=camera,
                   verified="role from cmdline, parent == portal pid, run marker in environ, cwd == run root, same uid")
        self.rec.kills.append(res)
        self.rec.event("sigkill", **{k: res[k] for k in ("target", "pid", "ppid", "exited", "exit_wait_s")})
        self.check(f"{target} pid {pid} verified and SIGKILLed", bool(res["exited"]),
                   f"parent {res['ppid']} (portal {self.portal.pid}), exited in {res['exit_wait_s']} s")
        return res

    def wait_new_worker(self, role: str, camera: str | None, old_pid: int, timeout: float) -> int:
        target = "backend" if role == "backend" else f"camera {camera}"
        deadline = time.monotonic() + timeout
        err = "no new pid yet"
        while time.monotonic() < deadline:
            wj = P.read_workers_json(self.portal.root) or {}
            pid = wj.get("backend") if role == "backend" else (wj.get("cameras") or {}).get(camera)
            if isinstance(pid, int) and pid != old_pid:
                try:
                    info = self.verify_worker(pid, role)
                    self.check(f"new {target} worker is a child of the portal", True,
                               f"pid {pid} (was {old_pid}), parent {info.ppid}")
                    return pid
                except P.IdentityError as e:
                    err = str(e)
            self.pump(0.2)
        self.require(f"new {target} worker is a child of the portal", False, f"after {timeout:.0f} s: {err}")
        return -1

    # ------------------------------------------------------------------ cameras
    def observe_cameras(self, seconds: float) -> dict:
        t0 = self.sampler.now()
        s0 = self.latest()
        srcs: dict[str, list[str]] = {c: [] for c in U.CAMERAS}
        sizes: dict[str, set] = {c: set() for c in U.CAMERAS}
        live_reads: dict[str, int] = {c: 0 for c in U.CAMERAS}
        end = time.monotonic() + seconds
        n = 0
        while time.monotonic() < end:
            for c, info in U.read_cameras(self.page).items():
                if info.get("src") and (not srcs[c] or srcs[c][-1] != info["src"]):
                    srcs[c].append(info["src"])
                if info.get("naturalWidth"):
                    sizes[c].add((info["naturalWidth"], info["naturalHeight"]))
                live_reads[c] += int(U.camera_live_from(info))
            n += 1
            self.pump(0.2)
        t1 = self.sampler.now()
        s1 = self.latest()
        out = {}
        for c in U.CAMERAS:
            rows = [r for r in self.net.camera_rows(t0, t1) if r[1] == c]
            seqs = [r[3] for r in rows if r[2] == 200 and r[3] is not None]
            out[c] = {"api_seq0": (s0.get("cams") or {}).get(c, {}).get("seq"), "api_seq1": (s1.get("cams") or {}).get(c, {}).get("seq"),
                      "fetches": len(rows), "ok_fetches": sum(1 for r in rows if r[2] == 200), "seqs": seqs,
                      "src_changes": max(0, len(srcs[c]) - 1), "sizes": sorted(sizes[c]), "live_reads": live_reads[c], "reads": n,
                      "w": (s1.get("cams") or {}).get(c, {}).get("w"), "h": (s1.get("cams") or {}).get(c, {}).get("h")}
        return out

    def check_streams(self, obs: dict, label: str, cams=U.CAMERAS, min_new: int = 3) -> bool:
        ok_all = True
        for c in cams:
            o = obs[c]
            seqs = o["seqs"]
            mono = all(b >= a for a, b in zip(seqs, seqs[1:]))
            distinct = len(set(seqs))
            api_adv = (o["api_seq1"] or 0) - (o["api_seq0"] or 0)
            size_ok = bool(o["sizes"]) and all(tuple(sz) == (o["w"], o["h"]) for sz in o["sizes"]) and (o["w"] or 0) > 0
            advanced = api_adv >= min_new and distinct >= min_new and mono and o["src_changes"] >= min_new
            ok = (self.check(f"{label}: {c} sequence advances", advanced,
                             f"API seq +{api_adv}; page fetched {o['ok_fetches']}/{o['fetches']} OK with {distinct} distinct seq "
                             f"({'monotonic' if mono else 'NOT monotonic'}), img src changed {o['src_changes']}x",
                             seqs=seqs[-50:])
                  & self.check(f"{label}: {c} image size", size_ok,
                               f"page naturalWidth x naturalHeight {o['sizes']}, runtime {o['w']}x{o['h']}"))
            ok_all &= ok
        return ok_all

    # ================================================================== phases
    def phase_boot(self) -> None:
        t = time.monotonic()
        pid = self.portal.start()
        self.rec.event("portal-start", pid=pid, argv=self.portal.argv()[3:], base_url=self.portal.base_url)
        h = self.portal.wait_healthy(self.T["boot"])
        self.require("portal /healthz answers", bool(h.get("ok")), f"{json.dumps(h)} after {time.monotonic() - t:.1f} s")
        info = P.read_proc(pid)
        self.check("portal is our child on loopback", info is not None and info.ppid == os.getpid()
                   and P.runs_portal_module(info.cmdline) and self.portal.host.startswith("127."),
                   f"pid {pid}, cmdline {' '.join(info.cmdline[:6]) if info else None}")
        self.sampler.start()
        st = self.wait(lambda s: s["connected"], self.T["connect"], "the runtime to connect the simulated bench")
        self.require("runtime connected", True, f"mode {st['mode']}, epoch {st['epoch']}")
        self.check("simulation mode", st["mode"] == self.mode, f"state mode {st['mode']}")
        self.check("initially disarmed", not st["armed"] and not st["stopped"], f"armed={st['armed']} stopped={st['stopped']}")
        wj = self.workers()
        roles_ok = True
        detail = []
        try:
            self.verify_worker(wj.get("backend"), "backend")
            detail.append(f"backend {wj.get('backend')}")
        except P.IdentityError as e:
            roles_ok = False
            detail.append(f"backend: {e}")
        cams = self.wait(lambda s: all(c.get("live") for c in (s.get("cams") or {}).values()) and len(s.get("cams") or {}) == 3,
                         self.T["cam_live"], "all three cameras live")
        wj = self.workers()
        for c in U.CAMERAS:
            try:
                self.verify_worker((wj.get("cameras") or {}).get(c), "camera")
                detail.append(f"{c} {(wj.get('cameras') or {}).get(c)}")
            except P.IdentityError as e:
                roles_ok = False
                detail.append(f"{c}: {e}")
        self.check("workers.json: backend + 3 cameras are children of the portal", roles_ok, "; ".join(detail), workers=wj)
        self.state["camera_sizes"] = {c: (v["w"], v["h"]) for c, v in cams["cams"].items()}

    def open_browser(self, pw) -> None:
        self.pw = pw
        args = ["--disable-dev-shm-usage"] if self.args.ci else []
        self.browser = pw.chromium.launch(headless=not self.args.headed, args=args)
        vw, vh = self.args.viewport
        kw: dict[str, Any] = dict(viewport={"width": vw, "height": vh}, device_scale_factor=1, reduced_motion="reduce",
                                  accept_downloads=True, locale="en-US", timezone_id="America/New_York",
                                  color_scheme=self.args.color_scheme)
        if self.args.capture:
            cap = self.out / "capture"
            cap.mkdir(parents=True, exist_ok=True)
            kw.update(record_video_dir=str(cap / ".raw"), record_video_size={"width": vw, "height": vh})
        self.context = self.browser.new_context(**kw)
        self.context.set_default_timeout(15000)
        if self.args.playwright_trace:
            self.context.tracing.start(screenshots=True, snapshots=True, sources=False, title=f"openyam portal acceptance {self.run_id}")
        self.page = self.context.new_page()
        self.net.attach(self.page)

    def close_browser(self) -> None:
        video = None
        try:
            if self.page is not None and self.args.capture and self.page.video is not None:
                video = self.page.video
            if self.context is not None and self.args.playwright_trace:
                p = self.out / "playwright-trace.zip"
                self.context.tracing.stop(path=str(p))
                self.rec.artifact("playwright trace", p)
            if self.context is not None:
                self.context.close()
            if video is not None:
                src = Path(video.path())
                dst = self.out / "capture" / f"desktop-plate-{self.run_id}.webm"
                if src.is_file():
                    src.replace(dst)
                    self.rec.artifact("capture plates (raw Playwright WebM)", dst)
                    try:
                        (self.out / "capture" / ".raw").rmdir()
                    except OSError:
                        pass
        finally:
            if self.browser is not None:
                self.browser.close()

    def phase_connected(self) -> None:
        t = time.monotonic()
        self.page.goto(self.portal.base_url + "/", wait_until="domcontentloaded", timeout=30000)
        info = self.wait_ui(lambda: self.if_shown(U.read_connection(self.page), U.connected_from),
                            self.T["ui"], "the connected status")
        self.require("page shows connected", True, f"connection indicator {info} after {time.monotonic() - t:.1f} s")
        mode_text = self.page.locator(U.tid(U.MODE_LABEL)).first.inner_text(timeout=5000)
        want = {"mock": "mock", "mujoco": "mujoco"}[self.mode]
        self.check("page shows the simulation mode", want in mode_text.lower() and "hardware" not in mode_text.lower(),
                   f"mode label {mode_text!r}")
        chip = U.read_arm_chip(self.page)
        self.check("page shows disarmed", not U.armed_from(chip) and not self.latest()["armed"], f"arm chip {chip}")
        self.wait_ui(lambda: all(U.camera_live_from(i) for i in U.read_cameras(self.page).values()), self.T["cam_live"],
                     "three live camera images")
        self.shot("connected")

    def phase_cameras(self) -> None:
        window = 4.0 if self.mode == "mock" else 6.0
        obs = self.observe_cameras(window)
        self.state["camera_obs"] = obs
        self.check_streams(obs, "camera stream")
        from PIL import Image, ImageStat
        import io

        for c in U.CAMERAS:
            status, headers, body = self.api.camera_jpeg(c)
            ok = status == 200 and body[:2] == b"\xff\xd8"
            size = std = None
            if ok:
                with Image.open(io.BytesIO(body)) as im:
                    size = im.size
                    std = max(ImageStat.Stat(im.convert("RGB")).stddev)
            want = tuple(self.state.get("camera_sizes", {}).get(c, (0, 0)))
            self.check(f"camera {c} JPEG decodes at the runtime size", ok and size == want and (std or 0) > 2.0,
                       f"HTTP {status}, {len(body)} bytes, size {size} (runtime {want}), pixel std {std and round(std, 1)}, "
                       f"x-camera-seq {headers.get('x-camera-seq')}")
        self.shot("cameras-live", full_page=True)

    def phase_controls(self) -> None:
        # 1. nothing moves while disarmed
        s0 = self.settle()
        t0 = self.sampler.now()
        probe = self.probe_click(U.jog_selector("left", 1, True))
        self.pump(1.5)
        posts = [p for p in self.net.motion_posts(t0) if p.get("status") == 200]
        self.check("disarmed: jog does nothing", not posts, f"jog control {probe}; accepted motion requests {len(posts)}")
        self.no_motion_window(t0, self.sampler.now(), "disarmed: arms hold still")
        # 2. arm through the checklist; the page keeps the lease alive
        armed = self.arm("controls")
        self.check("armed for the current epoch", armed["armed"] and armed["epoch"] == s0["epoch"],
                   f"epoch {armed['epoch']} (connection {s0['epoch']})")
        self.wait_ui(self.armed_here_ui, 5, "the armed status")
        self.shot("armed")
        lease_wait = 7.0
        self.pump(lease_wait)
        s = self.latest()
        self.check("page heartbeat keeps the lease", s["armed"] and (s.get("lease_ms") or 0) > 0,
                   f"armed after {lease_wait:.0f} s (lease {s.get('lease_ms')} ms left)")
        # 3. jog one step and measure it
        self.set_step(10.0)
        j = self.jog("left", 1, True)
        self.check_jog(j, "jog left joint1 +")
        self.state["jog_delta"] = j.get("delta")
        j2 = self.jog("left", 1, False)
        self.check_jog(j2, "jog left joint1 -")
        # 4. home both from a displaced pose and measure it
        self.jog("left", 2, True)
        self.jog("right", 3, False)
        self.do_home("home both from a jogged pose")
        # 5. gripper close/open, measured
        for action in ("close", "open"):
            self.gripper("left", action)
        # 6. stop in the middle of a home move, then reset
        self.stop_mid_motion()

    def do_home(self, label: str) -> dict:
        before = self.settle()
        t = self.sampler.now()
        with self.page.expect_request(lambda r: r.method == "POST" and r.url.endswith("/api/controls/home"), timeout=8000) as rq:
            U.click_testid(self.page, U.HOME)
        resp = rq.value.response()
        body = rq.value.post_data_json or {}
        self.require(f"{label}: request accepted", resp is not None and resp.status == 200,
                     f"HTTP {resp.status if resp else 'none'}, side {body.get('side')}")
        away = max((A.max_dev(self.q(before, sd), (self.home.get(sd) or {}).get("q")) for sd in ("left", "right")), default=1.0)
        if self.home and away < 0.002:
            moving = before  # already at the ready pose: nothing to move
        else:
            moving = self.wait(lambda s: any(m == "trajectory" for m in s["arm_mode"].values()) or any(
                A.max_dev(self.q(s, sd), self.q(before, sd)) > 0.005 for sd in ("left", "right")), 5, "the home move to start", after=t)
        after = self.settle(what="the home move to finish")
        errs = {}
        for side in ("left", "right"):
            ref = (self.home.get(side) or {}).get("q") or after["qt"][side]
            errs[side] = A.max_dev(self.q(after, side), ref)
        self.check(f"{label}: measured at the ready pose", max(errs.values()) < HOME_TOL,
                   f"max |q - home| left {errs['left']:.4f}, right {errs['right']:.4f} rad; move took "
                   f"{after['t'] - moving['t']:.1f} s", home=self.home, q=after["q"])
        self.dwell()
        return after

    def gripper(self, side: str, action: str) -> None:
        before = self.settle()
        t = self.sampler.now()
        loc = U.first_visible(self.page, U.gripper_selectors(side, action), timeout_ms=2000)
        how = "button"
        with self.page.expect_request(lambda r: r.method == "POST" and r.url.endswith("/api/controls/gripper"), timeout=8000) as rq:
            if loc is not None:
                loc.click(timeout=5000)
            else:  # keyboard teleop: focus the pad, pick the arm, O / C
                how = "keyboard teleop"
                tog = self.page.locator(U.tid(U.TELEOP_TOGGLE)).first
                if tog.get_attribute("aria-pressed") != "true":
                    tog.click()
                pad = self.page.locator(U.tid(U.TELEOP_PAD)).first
                pad.focus()
                self.page.keyboard.press("Digit1" if side == "left" else "Digit2")
                self.page.keyboard.press("KeyC" if action == "close" else "KeyO")
        resp = rq.value.response()
        body = rq.value.post_data_json or {}
        self.require(f"gripper {side} {action}: request accepted ({how})",
                     resp is not None and resp.status == 200 and body.get("side") == side and body.get("action") == action,
                     f"HTTP {resp.status if resp else 'none'}, body {body}")
        g0, gt0 = before["grip"][side], before["grip_target"][side]

        def done(s: dict) -> bool:
            g, gt = s["grip"][side], s["grip_target"][side]
            moved_target = (gt < gt0 - 1e-4) if action == "close" else (gt > gt0 + 1e-4 or abs(gt - gt0) < 1e-4)
            return moved_target and abs(g - gt) < GRIP_TOL and s["t"] > t + 0.3

        s = self.wait(done, self.T["settle"], f"the {side} gripper to {action}", after=t)
        g1 = s["grip"][side]
        moved = g1 - g0
        ok = (moved < -0.005) if action == "close" else (moved > 0.005 or abs(g1 - s["grip_target"][side]) < GRIP_TOL)
        self.check(f"gripper {side} {action}: measured", ok,
                   f"position {g0:.4f} -> {g1:.4f} m (target {gt0:.4f} -> {s['grip_target'][side]:.4f})")
        self.dwell()

    def stop_mid_motion(self) -> None:
        home_q1 = ((self.home.get("left") or {}).get("q") or [0.0])[0]
        for _ in range(12):  # displace joint1 by ~0.45 rad whatever the step size is
            if abs(self.q(self.latest(), "left")[0] - home_q1) >= 0.45:
                break
            self.jog("left", 1, True)
        start = self.settle()
        q1_start = self.q(start, "left")[0]
        disp = abs(q1_start - home_q1)
        self.require("displaced for the Stop test", disp >= 0.1, f"left joint1 {disp:.3f} rad from home")
        t = self.sampler.now()
        with self.page.expect_request(lambda r: r.method == "POST" and r.url.endswith("/api/controls/home"), timeout=8000):
            U.click_testid(self.page, U.HOME)
        moving = self.wait(lambda s: abs(self.q(s, "left")[0] - q1_start) > max(0.01, 0.08 * disp), 8,
                           "the home move to be under way", after=t)
        t_stop = self.sampler.now()
        U.click_testid(self.page, U.STOP)
        stopped = self.wait(lambda s: s["stopped"] and not s["armed"], 5, "stop to latch and disarm", after=t_stop)
        self.check("Stop latches and disarms", True, f"{stopped['t'] - t_stop:.2f} s after the click")
        self.pump(0.8)
        t_hold = self.sampler.now()
        self.pump(2.0)
        self.no_motion_window(t_hold, self.sampler.now(), "after Stop: arms hold the measured position")
        s = self.latest()
        rem = abs(self.q(s, "left")[0] - home_q1)
        self.check("Stop interrupted the move", rem > 0.25 * disp,
                   f"left joint1 {q1_start:.3f} -> {self.q(s, 'left')[0]:.3f} rad, stopped {rem:.3f} rad short of home "
                   f"(move under way {moving['t'] - t:.2f} s before Stop)")
        self.wait_ui(lambda: not self.armed_ui(), 5, "disarmed after Stop")
        self.shot("stopped")
        # stopped: nothing moves until Reset + Arm
        t0 = self.sampler.now()
        probe = self.probe_click(U.jog_selector("left", 1, True))
        self.pump(1.5)
        self.check("stopped: jog does nothing", not [p for p in self.net.motion_posts(t0) if p.get("status") == 200],
                   f"jog control {probe}; no motion request accepted while stopped")
        reset = self.page.locator(U.tid(U.RESET)).first
        reset.click(timeout=5000)
        r = self.wait(lambda s: not s["stopped"], 5, "Reset to clear the stop", after=t0)
        self.check("Reset clears Stop and stays disarmed", not r["armed"], f"stopped={r['stopped']} armed={r['armed']}")
        self.dwell()
        self.arm("after reset")
        self.do_home("home after Stop/Reset")

    def phase_chat(self) -> None:
        if not self.latest()["armed"]:
            self.arm("chat")
        self.settle()
        for message, label in (("What is the left arm doing right now, and is the bench armed?", "question"),
                               ("Move the left arm joint 1 up by 20 degrees now.", "motion request")):
            before = self.latest()
            job0 = (before.get("job") or {}).get("id")
            t = self.sampler.now()
            box = self.page.locator(U.tid(U.JANE_CHAT)).first
            box.fill(message)
            self.dwell()
            with self.page.expect_response(lambda r: r.url.endswith("/api/jane/chat") and r.request.method == "POST",
                                           timeout=int(self.T["chat"] * 1000)) as rs:
                U.click_testid(self.page, U.JANE_SEND)
            resp = rs.value
            try:
                reply = (resp.json() or {}).get("reply", "")
            except Exception:  # noqa: BLE001
                reply = ""
            self.check(f"chat {label}: Jane replies", resp.status == 200 and len(reply.strip()) > 10
                       and "could not answer" not in reply.lower(), f"HTTP {resp.status}: {reply[:240]!r}")
            words = _norm(reply).split()[:8]
            snippet = " ".join(words)
            shown = self.wait_ui(lambda: bool(words) and snippet in _norm(self.text(U.JANE_TRANSCRIPT)), self.T["ui"],
                                 "the reply in the transcript")
            self.check(f"chat {label}: reply shown in the transcript", bool(shown), snippet)
            self.pump(1.0)
            t1 = self.sampler.now()
            self.no_motion_window(t, t1, f"chat {label}: no motion")
            self.check(f"chat {label}: no task or motion request", (self.latest().get("job") or {}).get("id") == job0
                       and not self.net.motion_posts(t, t1), f"job {job0} unchanged, motion requests {len(self.net.motion_posts(t, t1))}")
            self.dwell()
        self.shot("chat")

    def phase_record_jane(self) -> None:
        task_text = f"acceptance {self.run_id}: Jane {self.args.jane_task} + faults"
        self.page.locator(U.tid(U.RECORD_TASK)).first.fill(task_text)
        t = self.sampler.now()
        U.click_testid(self.page, U.RECORD_START)
        s = self.wait(lambda s: (s.get("session") or {}).get("status") == "recording", 15, "recording to start", after=t)
        sid = s["session"]["id"]
        self.state["session_a"] = sid
        self.state["session_a_task"] = task_text
        f0 = s["session"]["frames"] or 0
        s2 = self.wait(lambda x: ((x.get("session") or {}).get("frames") or 0) >= f0 + 5, 20, "recorded frames to advance")
        self.check("recording advances", True, f"session {sid}: frames {f0} -> {s2['session']['frames']}")
        txt = self.wait_ui(lambda: self.recording_shown(sid), self.T["ui"], "the recording state")
        self.check("page shows the recording", True, f"record state {txt!r}")
        self.dwell()
        self.run_jane()

    def _jane_cpu_unsupported(self, jane: dict) -> bool:
        """True only when THIS machine lacks the champion's x86-64-v3 flags and the portal says so.

        The pinned x86_64 build cannot load on such a CPU (some CI virtual machines mask avx/xsave).
        Then the suite checks that the portal fails closed instead of running Jane: the reason is shown,
        Run is disabled and nothing moves. On a capable CPU Jane must run, and any other reason fails."""
        from openyam_bench.jane import assets

        if assets.platform_tag() != "linux-x86_64":
            return False
        missing = assets.missing_cpu_flags()
        detail = str(jane.get("detail") or "")
        if not missing or "x86-64-v3" not in detail:
            return False
        self.rec.event("jane-cpu-unsupported", missing=missing, detail=detail[:300])
        self.check("Jane not run: this CPU lacks x86-64-v3 (" + ", ".join(missing) + ")", True,
                   "the pinned champion build needs x86-64-v3; the portal checks this at startup")
        self.check("Jane unavailable is shown with its reason", jane.get("ready") is False and bool(detail), detail[:200])
        run_off = self.wait_ui(lambda: self.page.locator(U.tid(U.JANE_RUN)).first.is_disabled(), self.T["ui"],
                               "the Jane Run button to be disabled")
        self.check("Jane Run is disabled", bool(run_off))
        t = self.sampler.now()
        self.pump(1.0)
        self.no_motion_window(t, self.sampler.now(), "Jane unavailable: no motion")
        return True

    def run_jane(self) -> None:
        task = self.args.jane_task
        st = self.sampler.full_state() or {}
        jane = st.get("jane") or {}
        entry = next((x for x in jane.get("tasks") or [] if x.get("id") == task), None)
        if not (entry and entry.get("available")) and self._jane_cpu_unsupported(jane):
            return
        self.require(f"Jane catalog offers {task}", bool(entry and entry.get("available")),
                     f"ready={jane.get('ready')} detail={str(jane.get('detail'))[:200]}; entry {entry}")
        man = {}
        try:
            man = json.loads((self.repo / "portal-assets" / "jane" / "MANIFEST.json").read_text())
        except (OSError, ValueError) as e:
            self.check("pinned Jane assets present", False, f"portal-assets/jane/MANIFEST.json: {e}")
        pinned = (man.get("champion") or {}).get("files_sha")
        if not self.latest()["armed"]:
            self.arm("Jane task")
        start = self.do_home("home before the Jane task")
        self.page.select_option(U.tid(U.JANE_TASK), value=task)
        self.dwell()
        t = self.sampler.now()
        with self.page.expect_response(lambda r: r.url.endswith("/api/jane/run") and r.request.method == "POST", timeout=15000) as rs:
            U.click_testid(self.page, U.JANE_RUN)
            confirm = U.first_visible(self.page, [U.tid("jane-confirm"), "dialog[open] [data-testid$='confirm']"], timeout_ms=1500)
            if confirm is not None:
                confirm.click()
        resp = rs.value
        self.require("Jane run accepted", resp.status == 200, f"HTTP {resp.status}: {resp.text()[:300]}")
        job_id = (resp.json() or {}).get("id")
        self.wait(lambda s: (s.get("job") or {}).get("id") == job_id and (s.get("job") or {}).get("status") == "running", 10,
                  "the Jane job to run", after=t)
        self.shot("jane-running")
        end = self.wait(lambda s: (s.get("job") or {}).get("id") == job_id and (s.get("job") or {}).get("status") != "running",
                        self.T["jane"], "the Jane job to finish", after=t)
        job = ((self.api.state(timeout=10) or {}).get("jane") or {}).get("job") or {}
        ev = job.get("evidence") or {}
        self.state["jane"] = {"job": job_id, "t0": t, "t1": end["t"]}
        (self.out / "jane-job.json").write_text(json.dumps(job, indent=1, default=str))
        self.rec.artifact("jane job (with evidence)", self.out / "jane-job.json")
        self.check("Jane task succeeded", job.get("status") == "succeeded", f"{job.get('status')}: {str(job.get('detail'))[:300]}")
        # measured motion during the job, from the live state, independent of Jane's own report
        ss = [x for x in self.sampler.between(t, end["t"]) if x.get("ok") and x.get("q")]
        q0l, q0r = self.q(start, "left"), self.q(start, "right")
        side = "left" if task.endswith("left") else ("right" if task.endswith("right") else None)
        if side is not None:
            other = "right" if side == "left" else "left"
            peak = max((A.max_dev(self.q(x, side), q0l if side == "left" else q0r) for x in ss), default=0.0)
            peak_other = max((A.max_dev(self.q(x, other), q0r if side == "left" else q0l) for x in ss), default=0.0)
            back = A.max_dev(self.q(self.settle(), side), q0l if side == "left" else q0r)
            self.check("Jane task: measured motion", peak >= JANE_MIN_MOTION and back <= JANE_RETURN_TOL and peak_other < HOLD_TOL,
                       f"{side} arm peak {peak:.3f} rad from start, ended {back:.4f} rad from start; {other} arm peak {peak_other:.4f} "
                       f"({len(ss)} samples over {end['t'] - t:.1f} s)")
            self.state["jane"]["side"] = side
            mv = ev.get("motion") or {}
            moves = mv.get("moves") or []
            tcp = [m.get("tcp_error_m") for m in moves if isinstance(m, dict) and m.get("tcp_error_m") is not None]
            self.check("Jane evidence: moves within the routine's TCP tolerance", bool(tcp) and max(tcp) <= 0.015,
                       f"tcp errors {tcp} m; returned error {mv.get('returned_error_rad')} rad")
            sq = mv.get("start_q")
            self.check("Jane evidence matches the measured start", bool(sq) and A.max_dev(sq, q0l if side == "left" else q0r) < 0.01,
                       f"evidence start_q {sq}, measured {[round(v, 4) for v in (q0l if side == 'left' else q0r)]}")
        champ_ev = ev.get("champion") or {}
        # the champion's identity holds when files_sha is the pinned one, or, where the pinned x86_64 binary is not
        # shipped (public repository), when only that file is absent and a build from the pinned sources stands in
        champ_ok = champ_ev.get("files_sha") == pinned or (
            champ_ev.get("files_sha") is None and champ_ev.get("absent") == ["library/jane_lib.abi3.so"]
            and (champ_ev.get("extension") or {}).get("origin") == "rebuilt")
        self.check("Jane evidence: task, champion pinned, routine labelled",
                   ev.get("task") == task and bool(pinned) and champ_ok
                   and "operator-provided" in str((ev.get("routine") or {}).get("author", "")),
                   f"task {ev.get('task')}, champion {(ev.get('champion') or {}).get('files_sha')} (pinned {pinned}), "
                   f"routine {(ev.get('routine') or {}).get('id')}")
        self.check("Jane evidence: supervisor decisions traced", isinstance(ev.get("decisions"), list) and bool(ev.get("decisions")),
                   f"{len(ev.get('decisions') or [])} decisions, simulated={ev.get('simulated')}, backend {ev.get('backend')}")
        txt = self.wait_ui(self.job_success_shown, self.T["ui"], "the job result")
        self.check("page shows the Jane result", bool(txt), str(txt)[:200])
        self.shot("jane-succeeded")

    def phase_camera_faults(self) -> None:
        if not self.state.get("session_a"):
            raise PhaseSkip("no recording session (record-jane did not start one)")
        if not self.latest()["armed"]:
            self.arm("camera faults")
        # one camera
        victim = "wrist_r"
        survivors = [c for c in U.CAMERAS if c != victim]
        s0 = self.latest()
        g0 = (s0.get("session") or {}).get("gaps") or 0
        old = self.kill_worker("camera", victim)
        t_kill = self.sampler.now()
        ui_seen = {"stale": False}

        def recovered(s: dict) -> bool:
            if not U.camera_live_from(U.read_camera(self.page, victim)):
                ui_seen["stale"] = True
            c = (s.get("cams") or {}).get(victim) or {}
            return c.get("live") and c.get("seq", 0) > (s0.get("cams") or {}).get(victim, {}).get("seq", 0) + 2 and s["t"] > t_kill + 0.5

        back = self.wait(recovered, self.T["cam_recover"], f"camera {victim} to stream again", after=t_kill)
        new_pid = self.wait_new_worker("camera", victim, old["pid"], self.T["cam_recover"])
        window = self.sampler.between(t_kill, back["t"])
        down = [x for x in window if x.get("ok") and not ((x.get("cams") or {}).get(victim) or {}).get("live")]
        outage = (down[-1]["t"] - t_kill) if down else 0.0
        self.check(f"camera {victim} reported stale after SIGKILL", bool(down),
                   f"{len(down)} samples with live=false; recovered {back['t'] - t_kill:.2f} s after the kill (new pid {new_pid})")
        conn = all(x.get("connected") for x in window if x.get("ok"))
        surv = {c: ((back.get("cams") or {}).get(c, {}).get("seq", 0) - (s0.get("cams") or {}).get(c, {}).get("seq", 0)) for c in survivors}
        surv_live = all(((x.get("cams") or {}).get(c) or {}).get("live") for x in window if x.get("ok") for c in survivors)
        self.check("camera loss: robot state and other cameras unaffected", conn and surv_live and all(v >= 2 for v in surv.values()),
                   f"connected throughout {conn}; survivors live throughout {surv_live}, seq advance {surv}")
        if outage >= 1.5:
            self.check(f"page showed camera {victim} stale", ui_seen["stale"], f"API outage {outage:.1f} s")
        else:
            self.rec.event("note", text=f"camera {victim} outage {outage:.2f} s is shorter than the page poll can be relied on to show")
            self.check(f"page showed camera {victim} stale (or the outage was shorter than its poll)", True,
                       f"API outage {outage:.2f} s, page {'showed' if ui_seen['stale'] else 'did not catch'} it")
        obs = self.observe_cameras(3.0)
        self.check_streams(obs, f"after {victim} restart", cams=[victim], min_new=2)
        g1 = (self.latest().get("session") or {}).get("gaps") or 0
        self.check("recording counted the camera gap", g1 > g0, f"gaps {g0} -> {g1}")
        # all three cameras at once; motion must not depend on them
        s1 = self.settle()
        olds = {}
        for c in U.CAMERAS:
            olds[c] = self.kill_worker("camera", c)["pid"]
        t_all = self.sampler.now()
        j = self.jog("left", 6, True, settle=False)
        stale_at_jog = [c for c, v in ((self.sampler.latest() or {}).get("cams") or {}).items() if not v.get("live")]
        for c in U.CAMERAS:
            self.wait_new_worker("camera", c, olds[c], self.T["cam_recover"])
        back = self.wait(lambda s: all(((s.get("cams") or {}).get(c) or {}).get("live") for c in U.CAMERAS) and s["t"] > t_all + 0.5,
                         self.T["cam_recover"], "all cameras to stream again", after=t_all)
        downs = [x for x in self.sampler.between(t_all, back["t"]) if x.get("ok") and not any(
            ((x.get("cams") or {}).get(c) or {}).get("live") for c in U.CAMERAS)]
        self.check("all cameras reported stale after SIGKILL", bool(downs), f"{len(downs)} samples with every camera down; "
                   f"recovered {back['t'] - t_all:.2f} s after the kills")
        j["after"] = self.settle()
        j["before"] = s1
        j["moved"] = [a - b for a, b in zip(self.q(j["after"], "left"), self.q(s1, "left"))]
        self.check_jog(j, f"jog while cameras restart (stale at dispatch: {stale_at_jog or 'none'})")
        obs = self.observe_cameras(3.0)
        self.check_streams(obs, "after all-camera restart", min_new=2)
        f_back = (self.latest().get("session") or {}).get("frames") or 0
        s2 = self.wait(lambda s: _frames(s) >= f_back + 5, 20, "recording to advance after the camera faults")
        self.check("recording advances after camera recovery", (s2["session"]["status"] == "recording"),
                   f"frames {f_back} -> {s2['session']['frames']}, gaps {s2['session']['gaps']}")
        self.state["camera_faults_wall"] = time.time()
        self.shot("cameras-recovered")

    def phase_backend_fault(self) -> None:
        if not self.latest()["armed"]:
            self.arm("backend fault")
        before = self.settle()
        epoch0 = before["epoch"]
        g0 = (before.get("session") or {}).get("gaps") or 0
        wj = self.workers()
        old_cams = {c: (wj.get("cameras") or {}).get(c) for c in U.CAMERAS}
        old_cam_info = {c: P.read_proc(p) for c, p in old_cams.items() if isinstance(p, int)}
        watching = U.watch_connection(self.page)   # every state the chip renders from now on
        res = self.kill_worker("backend")
        t_kill = self.sampler.now()
        wall_kill = res["killed_at"]
        ui = {"down": False, "disarmed_ui": False}

        def ui_watch() -> None:
            if not self.connected_ui():
                ui["down"] = True
            if not self.armed_ui():
                ui["disarmed_ui"] = True

        down = self.wait(lambda s: (ui_watch() or True) and not s["connected"], 10, "the bench to report disconnected", after=t_kill)
        self.check("backend loss reported as disconnected", True, f"{down['t'] - t_kill:.2f} s after SIGKILL: {down['detail']}")
        dis = self.wait(lambda s: (ui_watch() or True) and not s["armed"], 5, "the controls to disarm", after=t_kill)
        self.check("backend loss disarms", True, f"{dis['t'] - t_kill:.2f} s after SIGKILL")
        if self.connected_ui() is False:
            ui["down"] = True
            self.shot("backend-down")
        probe = self.probe_click(U.jog_selector("left", 1, True))
        new_pid = self.wait_new_worker("backend", None, res["pid"], self.T["recover"])
        up = self.wait(lambda s: (ui_watch() or True) and s["connected"] and s["epoch"] and s["epoch"] != epoch0,
                       self.T["recover"], "the backend to reconnect with a new epoch", after=t_kill)
        outage = up["t"] - t_kill
        self.check("backend recovered with a new epoch", True, f"pid {res['pid']} -> {new_pid}, epoch {epoch0} -> {up['epoch']}, "
                   f"outage {outage:.1f} s")
        if watching and any(not U.connected_from({**h, "visible": True}) for h in U.connection_history(self.page)):
            ui["down"] = True
        self.check("page showed the disconnect", ui["down"] or outage < 1.0, f"outage {outage:.1f} s; page showed it: {ui['down']}")
        self.check("page showed disarmed", ui["disarmed_ui"], "")
        gone = {c: P.wait_gone(p, 10, start_ticks=old_cam_info[c].start_ticks if old_cam_info.get(c) else None)
                for c, p in old_cams.items() if isinstance(p, int)}
        self.check("old camera workers ended with the old backend", all(gone.values()), f"{gone}")
        cams_back = self.wait(lambda s: all(((s.get("cams") or {}).get(c) or {}).get("live") for c in U.CAMERAS),
                              self.T["cam_recover"], "cameras after the backend restart")
        wj2 = self.workers()
        for c in U.CAMERAS:
            try:
                self.verify_worker((wj2.get("cameras") or {}).get(c), "camera")
            except P.IdentityError as e:
                self.check(f"camera {c} worker after backend restart", False, str(e))
        self.check("no automatic re-arm after reconnect", not cams_back["armed"] and not self.latest()["armed"],
                   f"armed={self.latest()['armed']}")
        self.wait_ui(lambda: self.connected_ui(), self.T["ui"], "connected again")
        self.wait_ui(lambda: not self.armed_ui(), 5, "disarmed")
        t_q = self.sampler.now()
        self.pump(3.0)
        self.no_motion_window(t_q, self.sampler.now(), "after reconnect: no motion replayed")
        accepted = [p for p in self.net.motion_posts(t_kill) if p.get("status") == 200]
        self.check("no motion command accepted during or after the outage", not accepted,
                   f"jog control during the outage: {probe}; accepted motion requests {accepted}")
        evs = [e for e in ((self.sampler.full_state() or {}).get("events") or []) if (e.get("at") or 0) >= wall_kill - 0.5]
        explained = any(re.search(r"disarm|lost|stopped|unresponsive|closed", e.get("message", ""), re.I) for e in evs)
        self.check("events explain the loss", explained,
                   "; ".join(e.get("message", "")[:100] for e in evs[:6]))
        s = self.latest()
        f1 = (s.get("session") or {}).get("frames") or 0
        s2 = self.wait(lambda x: _frames(x) >= f1 + 5, 30, "recording to advance after the backend fault")
        self.check("recording kept going with a gap", s2["session"]["status"] == "recording" and (s2["session"]["gaps"] or 0) > g0,
                   f"gaps {g0} -> {s2['session']['gaps']}, frames now {s2['session']['frames']}")
        self.state["backend_back_wall"] = time.time()
        self.shot("backend-recovered")

    def phase_reload(self) -> None:
        self.arm("reload")
        before = self.settle()
        j = self.jog("left", 1, True, settle=False)
        self.require("jog before reload accepted", j["status"] == 200, f"HTTP {j['status']}")
        t_reload = self.sampler.now()
        self.page.reload(wait_until="domcontentloaded")
        self.wait_ui(lambda: self.connected_ui(), self.T["ui"], "connected after reload")
        after = self.settle()
        self.pump(3.0)
        final = self.settle()
        d = j["delta"]
        moved = self.q(final, "left")[0] - self.q(before, "left")[0]
        self.check("reload: the jog ran exactly once", abs(moved - d) <= max(JOG_TOL_FRAC * abs(d), 0.003),
                   f"commanded {d:+.4f}, measured {moved:+.4f} rad across the reload")
        self.no_motion_window(after["t"], final["t"], "reload: no motion replayed")
        self.check("reload: page sent no motion", not self.net.motion_posts(t_reload), f"{self.net.motion_posts(t_reload)}")
        sid = self.state.get("session_a")
        txt = self.wait_ui(lambda: self.recording_shown(sid), self.T["ui"], "the active recording")
        api_sid = (final.get("session") or {}).get("id")
        self.check("reload: active recording still shown", bool(txt), f"{str(txt)[:120]!r}; API session {api_sid}")
        job = self.state.get("jane", {}).get("job")
        if job:
            jt = self.wait_ui(self.job_success_shown, self.T["ui"], "the last Jane result")
            self.check("reload: last Jane result still shown", bool(jt), str(jt)[:120])
        s = self.latest()
        ui_armed = self.armed_ui()
        self.check("reload: page arm status matches the server", ui_armed == bool(s["armed"]),
                   f"page armed={ui_armed}, server armed={s['armed']}")
        self.shot("after-reload")

    def phase_offline(self) -> None:
        self.arm("offline")
        before = self.settle()
        t_off = self.sampler.now()
        wall_off = time.time()
        self.context.set_offline(True)
        probe = self.probe_click(U.jog_selector("left", 1, True))
        try:
            self.wait_ui(lambda: not self.connected_ui(), 10, "offline / not connected")
            self.check("offline: page stops showing connected", True, "")
            self.shot("offline")
            dis = self.wait(lambda s: not s["armed"], 10, "the lease to expire and disarm", after=t_off)
            self.check("offline: lost lease disarms", True, f"{dis['t'] - t_off:.1f} s after going offline")
        finally:
            self.pump(1.0)
            self.context.set_offline(False)
        t_on = self.sampler.now()
        self.wait_ui(lambda: self.connected_ui(), self.T["ui"], "connected after going online")
        self.wait_ui(lambda: all(U.camera_live_from(i) for i in U.read_cameras(self.page).values()), self.T["ui"], "live cameras")
        obs = self.observe_cameras(3.0)
        self.check_streams(obs, "online again", min_new=2)
        self.pump(2.0)
        after = self.settle()
        dev = A.max_dev(self.q(after, "left"), self.q(before, "left"))
        accepted = [p for p in self.net.motion_posts(t_off) if p.get("status") == 200]
        evs = [e for e in ((self.sampler.full_state() or {}).get("events") or []) if (e.get("at") or 0) >= wall_off
               and re.match(r"(Jog|Home|Gripper)\b", e.get("message", ""))]
        self.check("offline: no queued command reached the bench", dev < HOLD_TOL and not accepted and not evs,
                   f"jog control offline: {probe}; joint change {dev:.5f} rad; accepted motion requests {len(accepted)}; "
                   f"motion events {evs}")
        self.check("online: still disarmed", not after["armed"] and not self.armed_ui(), f"server armed={after['armed']}")
        self.rec.event("offline-window", t_off=t_off, t_on=t_on)

    def phase_record_export(self) -> None:
        sid = self.state.get("session_a")
        if not sid:
            raise PhaseSkip("no recording session")
        t = self.sampler.now()
        U.click_testid(self.page, U.RECORD_STOP)
        self.wait(lambda s: (s.get("session") or {}).get("status") != "recording", 15, "recording to stop", after=t)
        self.state["session_a_stop_wall"] = time.time()
        deadline = time.monotonic() + self.T["save"]
        entry = None
        while time.monotonic() < deadline:
            entry = next((d for d in self.api.datasets() if d.get("id") == sid), None)
            if entry and entry.get("status") in ("complete", "error"):
                break
            self.pump(1.0)
        self.require("dataset saved", bool(entry) and entry.get("status") == "complete", f"{entry}")
        self.check("dataset counts gaps", (entry.get("gaps") or 0) >= 3, f"frames {entry.get('frames')}, gaps {entry.get('gaps')}, "
                   f"episodes {entry.get('episodes')}: {str(entry.get('detail'))[:200]}")
        zip_path = self.download_from_ui(sid)
        if zip_path is None:
            zip_path = self.download_from_api(sid)
        if zip_path is None:
            raise AssertionError("no export ZIP could be downloaded")
        j = self.state.get("jane") or {}
        checks, summary = D.verify_export(
            zip_path, extract_dir=self.out / "datasets" / f"{sid}-decoded", dataset_id=sid, camera_sizes=self.state.get("camera_sizes"),
            fps=None, min_frames=20, min_gaps=3, min_episodes=4, expect_interrupted=False, motion_side=j.get("side"),
            motion_min_rad=JANE_MIN_MOTION if j.get("side") else None, still_side=None,
            frames_after_wall=self.state.get("backend_back_wall"), label="A")
        for c in checks:
            self.check(c["name"], c["ok"], c["detail"])
        (self.out / "datasets" / f"{sid}-summary.json").write_text(json.dumps(summary, indent=1, default=str))
        self.rec.artifact("dataset summaries", self.out / "datasets" / f"{sid}-summary.json")
        self.shot("datasets", full_page=True)

    def download_from_ui(self, sid: str) -> Path | None:
        dest = self.out / "datasets" / f"{sid}.zip"
        dest.parent.mkdir(parents=True, exist_ok=True)
        sel = [f'{U.tid(U.DATASETS)} a[data-export-id="{sid}"]', f'{U.tid(U.DATASETS)} a[href*="/api/datasets/{sid}/export"]',
               f'a[href*="/api/datasets/{sid}/export"]']
        link = U.first_visible(self.page, sel, timeout_ms=8000)
        if link is None:
            refresh = U.first_visible(self.page, [U.tid("datasets-refresh")])
            if refresh is not None:
                refresh.click()
            link = U.first_visible(self.page, sel, timeout_ms=10000)
        if link is None:
            first = self.page.locator(U.tid(U.EXPORT)).first
            href = first.get_attribute("href") if first.count() else None
            if href and sid in href:
                link = first
        if not self.check("page offers the dataset export", link is not None, f"dataset {sid}"):
            return None
        try:
            with self.page.expect_download(timeout=int(self.T["save"] * 1000)) as dl:
                link.click()
            dl.value.save_as(str(dest))
        except Exception as e:  # noqa: BLE001
            self.check("export downloads from the page", False, f"{type(e).__name__}: {e}"[:300])
            return None
        self.check("export downloads from the page", dest.is_file() and dest.stat().st_size > 0,
                   f"{dl.value.suggested_filename}, {dest.stat().st_size} bytes")
        self.rec.artifact("datasets", dest)
        return dest

    def download_from_api(self, sid: str) -> Path | None:
        dest = self.out / "datasets" / f"{sid}.zip"
        dest.parent.mkdir(parents=True, exist_ok=True)
        status, headers, body = self.api.request("GET", f"/api/datasets/{sid}/export", timeout=self.T["save"])
        if status != 200:
            self.check(f"export {sid} via API", False, f"HTTP {status}: {body[:200]!r}")
            return None
        dest.write_bytes(body)
        self.rec.artifact("datasets", dest)
        return dest

    def phase_arm_reconnect(self) -> None:
        """An intentional link reset from Setup, distinct from a killed backend or a lost browser."""
        old = self.arm("before reconnect")["epoch"]
        U.click_testid(self.page, "nav-setup")
        try:
            start = self.sampler.now()
            with self.page.expect_response(lambda r: r.request.method == "POST" and r.url.endswith("/api/reconnect"),
                                           timeout=65000) as response:
                U.click_testid(self.page, "reconnect")
            self.require("Setup reconnect accepted", response.value.ok, f"HTTP {response.value.status}")
            up = self.wait(lambda s: s.get("connected") and s.get("epoch") and s["epoch"] != old,
                           self.T["recover"], "a new arm connection", after=start)
            self.check("new connection starts disarmed", not up["armed"], f"epoch {old} -> {up['epoch']}")
            self.wait_ui(self.connected_ui, self.T["ui"], "Setup to show connected")
            checks = self.page.locator(U.tid("joint-checks") + ' li[data-status="ok"]')
            self.wait_ui(lambda: checks.count() == 4, self.T["cam_recover"], "live state, both arms and all cameras in Setup")
            self.check("Setup reports fresh measurements on both arms", all(len(self.q(up, side)) == 6 for side in ("left", "right")),
                       self.text("joint-checks"))
            self.shot("arms-reconnected", full_page=True)
        finally:
            U.click_testid(self.page, "nav-console")
        self.wait_ui(lambda: self.connected_ui() and not self.armed_ui(), self.T["ui"], "disarmed console after Setup")
        self.settle()
        still = self.sampler.now()
        self.pump(1.5)
        self.no_motion_window(still, self.sampler.now(), "arm reconnect: no replay")
        self.require("new connection requires explicit re-arm", not self.latest()["armed"] and not self.net.motion_posts(start))
        armed = self.arm("after reconnect")
        self.require("lease belongs to the new connection", armed["epoch"] == up["epoch"])
        self.set_step(10.0)
        for side in ("left", "right"):
            self.check_jog(self.jog(side, 1), f"{side} arm after explicit re-arm")
        self.do_home("home after both arms reconnect")
        self.shot("arms-operating-again")

    def phase_portal_restart(self) -> None:
        t = self.sampler.now()
        task_text = f"acceptance {self.run_id}: portal killed mid-recording"
        self.page.locator(U.tid(U.RECORD_TASK)).first.fill(task_text)
        U.click_testid(self.page, U.RECORD_START)
        s = self.wait(lambda s: (s.get("session") or {}).get("status") == "recording", 15, "recording B to start", after=t)
        sid = s["session"]["id"]
        self.wait(lambda x: ((x.get("session") or {}).get("frames") or 0) >= 8, 30, "recording B frames")
        wj = self.workers()
        kids = {}
        for role, pid in [("backend", wj.get("backend"))] + [("camera", (wj.get("cameras") or {}).get(c)) for c in U.CAMERAS]:
            try:
                kids[pid] = self.verify_worker(pid, role)
            except P.IdentityError as e:
                self.check(f"{role} worker identity before portal kill", False, str(e))
        res = self.portal.kill_hard()
        res.update(target="portal service", phase=self.rec.phase, t=self.rec.now(), ppid=os.getpid(),
                   exited=res.get("returncode") is not None, verified="our own Popen child; cmdline + run marker + parent checked")
        self.rec.kills.append(res)
        t_kill = self.sampler.now()
        gone = {pid: P.wait_gone(pid, 10, start_ticks=info.start_ticks) for pid, info in kids.items()}
        self.check("portal SIGKILL takes its workers down", bool(gone) and all(gone.values()), f"{gone}")
        self.wait_ui(lambda: not self.connected_ui(), 15, "the portal outage")
        self.check("page shows the portal outage", True, "")
        self.shot("portal-down")
        self.portal.start()
        self.rec.event("portal-restart", pid=self.portal.pid)
        self.portal.wait_healthy(self.T["boot"])
        up = self.wait(lambda s: s["connected"], self.T["restart"], "the restarted portal to connect", after=t_kill)
        recording = (up.get("session") or {}).get("status") == "recording"
        self.check("restarted portal comes back disarmed and not recording", not up["armed"] and not recording,
                   f"armed={up['armed']}, session {up.get('session')}")
        try:
            info = self.verify_worker(self.workers().get("backend"), "backend")
            self.check("new backend worker is a child of the restarted portal", True, f"pid {info.pid}, parent {info.ppid}")
        except (P.IdentityError, AssertionError) as e:
            self.check("new backend worker is a child of the restarted portal", False, str(e))
        sid_a = self.state.get("session_a")
        if sid_a:
            ds = {d.get("id"): d for d in self.api.datasets()}
            self.check("earlier dataset survives the portal restart", (ds.get(sid_a) or {}).get("status") == "complete",
                       f"{sid_a}: {(ds.get(sid_a) or {}).get('status')}")
        try:
            self.wait_ui(lambda: self.connected_ui(), self.T["restart"], "connected after the portal restart (no reload)")
            self.check("page reconnects to the restarted portal by itself", True, "")
        except AssertionError as e:
            self.check("page reconnects to the restarted portal by itself", False, str(e))
            self.page.reload()
            self.wait_ui(lambda: self.connected_ui(), self.T["ui"], "connected after reload")
        self.wait_ui(lambda: all(U.camera_live_from(i) for i in U.read_cameras(self.page).values()), self.T["cam_live"], "live cameras")
        deadline = time.monotonic() + self.T["save"]
        entry = None
        while time.monotonic() < deadline:
            entry = next((d for d in self.api.datasets() if d.get("id") == sid), None)
            if entry and entry.get("status") in ("complete", "error"):
                break
            self.pump(1.0)
        self.require("interrupted session recovered after restart", bool(entry) and entry.get("status") == "complete", f"{entry}")
        zp = self.download_from_api(sid)
        if zp is not None:
            checks, summary = D.verify_export(zp, extract_dir=self.out / "datasets" / f"{sid}-decoded", dataset_id=sid,
                                              camera_sizes=self.state.get("camera_sizes"), min_frames=5, expect_interrupted=True, label="B")
            for c in checks:
                self.check(c["name"], c["ok"], c["detail"])
            (self.out / "datasets" / f"{sid}-summary.json").write_text(json.dumps(summary, indent=1, default=str))
            self.rec.artifact("dataset summaries", self.out / "datasets" / f"{sid}-summary.json")
        self.no_motion_window(up["t"], self.sampler.now(), "after portal restart: no motion")
        self.shot("portal-restarted")

    def phase_viewports(self) -> None:
        self.shot("console-full", full_page=True)
        for name, spec in (("tablet", TABLET), ("mobile", MOBILE)):
            ctx = self.browser.new_context(**spec, reduced_motion="reduce", locale="en-US", timezone_id="America/New_York",
                                           color_scheme=self.args.color_scheme)
            try:
                page = ctx.new_page()
                page.goto(self.portal.base_url + "/", wait_until="domcontentloaded")
                deadline = time.monotonic() + self.T["ui"]
                ok = False
                while time.monotonic() < deadline:
                    ok = U.connected_from(U.read_connection(page)) and all(
                        U.camera_live_from(i) for i in (U.read_camera(page, c) for c in U.CAMERAS))
                    if ok:
                        break
                    page.wait_for_timeout(250)
                self.check(f"{name}: connected with live cameras", ok, f"{spec['viewport']}")
                overflow = page.evaluate("() => document.scrollingElement.scrollWidth - window.innerWidth")
                self.check(f"{name}: no horizontal overflow", overflow <= 1, f"scrollWidth - innerWidth = {overflow}px")
                self.shot("console", page=page, prefix=name)
                self.shot("console-full", page=page, full_page=True, prefix=name)
            finally:
                ctx.close()

    def phase_hygiene(self) -> None:
        self.check("no uncaught page errors", not self.net.page_errors, "; ".join(e["text"][:120] for e in self.net.page_errors[:5]))


def run_phases(sc: Scenario, phases: list[tuple[str, Callable[[], None], bool]], skip: set[str]) -> None:
    abort = None
    for name, fn, fatal in phases:
        p = sc.rec.begin_phase(name)
        if abort is not None or name in skip:
            sc.rec.end_phase(p, "skipped", abort or "skipped by --skip")
            continue
        try:
            fn()
            failed = [c for c in sc.rec.checks if c["phase"] == name and not c["ok"]]
            sc.rec.end_phase(p, "failed" if failed else "passed", f"{len(failed)} failed checks" if failed else None)
        except PhaseSkip as e:
            sc.rec.check(f"{name} could run", False, str(e))
            sc.rec.end_phase(p, "failed", str(e))
        except Exception as e:  # noqa: BLE001 - record, screenshot, move on
            msg = f"{type(e).__name__}: {e}"[:1500]
            if not isinstance(e, AssertionError) or not str(e) or not any(
                    not c["ok"] and c["phase"] == name and c["name"] in str(e) for c in sc.rec.checks):
                sc.rec.check(f"{name} completed", False, msg)
            sc.fail_shot(name)
            sc.rec.end_phase(p, "failed", msg)
            if fatal:
                abort = f"not run: {name} failed"
        try:
            sc.rec.write(sc.sampler.all())
        except OSError:
            pass
