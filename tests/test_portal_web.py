"""Operator console static assets (openyam_bench/portal/web): structure, offline, contract selectors.

No browser here: static checks on the files, ``node --check`` on every module and Node unit tests of the
pure helpers in ``assets/lib.js``. The Node parts skip when ``node`` is not installed.
"""

from __future__ import annotations

import json
import re
import shutil
import subprocess
from html.parser import HTMLParser
from pathlib import Path

import pytest

WEB = Path(__file__).resolve().parents[1] / "openyam_bench" / "portal" / "web"
ASSETS = WEB / "assets"
NODE = shutil.which("node")

CONTRACT_TESTIDS = [
    "connection", "camera-top", "camera-wrist_l", "camera-wrist_r", "arm", "stop", "reset", "home",
    "record-task", "record-start", "record-stop", "jane-task", "jane-run", "jane-chat", "jane-send", "datasets",
]


class _Collect(HTMLParser):
    def __init__(self) -> None:
        super().__init__()
        self.testids: list[str] = []
        self.ids: list[str] = []
        self.refs: list[str] = []
        self.tags: list[tuple[str, dict]] = []
        self.inline_scripts = 0
        self._in_script = False

    def handle_starttag(self, tag, attrs):
        a = dict(attrs)
        self.tags.append((tag, a))
        if "data-testid" in a:
            self.testids.append(a["data-testid"])
        if "id" in a:
            self.ids.append(a["id"])
        for k in ("src", "href"):
            if k in a and a[k] and not a[k].startswith("#"):
                self.refs.append(a[k])
        if tag == "script":
            self._in_script = "src" not in a

    def handle_data(self, data):
        if self._in_script and data.strip():
            self.inline_scripts += 1

    def handle_endtag(self, tag):
        if tag == "script":
            self._in_script = False


@pytest.fixture(scope="module")
def page() -> _Collect:
    p = _Collect()
    p.feed((WEB / "index.html").read_text(encoding="utf-8"))
    return p


def _js() -> str:
    return "\n".join(f.read_text(encoding="utf-8") for f in sorted(ASSETS.glob("*.js")))


def test_files_present():
    for rel in ["index.html", "assets/console.js", "assets/lib.js", "assets/theme.js", "assets/console.css",
                "assets/fonts/inter-400.woff2", "assets/fonts/inter-700.woff2", "assets/fonts/OFL.txt",
                "assets/img/favicon-64.png", "assets/img/favicon-192.png"]:
        assert (WEB / rel).is_file(), rel


def test_contract_testids(page):
    static = set(page.testids)
    js = _js()
    for tid in CONTRACT_TESTIDS:
        assert tid in static, f"data-testid={tid} missing from index.html"
    # jog buttons and the first export link are generated from these templates
    assert '"data-testid": `jog-${side}-${j}-${dir > 0 ? "plus" : "minus"}`' in js
    assert '"data-testid": firstExport ? "export" : null' in js


def test_ids_and_testids_unique(page):
    dup_ids = {i for i in page.ids if page.ids.count(i) > 1}
    dup_tids = {t for t in page.testids if page.testids.count(t) > 1}
    assert not dup_ids, dup_ids
    assert not dup_tids, dup_tids


def test_camera_images_and_selects(page):
    by_tid = {a.get("data-testid"): (tag, a) for tag, a in page.tags if a.get("data-testid")}
    for name in ("top", "wrist_l", "wrist_r"):
        tag, a = by_tid[f"camera-{name}"]
        assert tag == "img" and a.get("alt")
    assert by_tid["jane-task"][0] == "select"
    assert by_tid["jane-chat"][0] == "textarea"
    assert by_tid["record-task"][0] == "input"


def test_local_refs_exist_and_offline(page):
    for ref in page.refs:
        assert not re.match(r"^[a-z]+:|^//", ref), f"external reference {ref}"
        assert (WEB / ref.split("?")[0]).is_file(), ref
    css = (ASSETS / "console.css").read_text(encoding="utf-8")
    for url in re.findall(r"url\(\s*['\"]?([^'\")]+)", css):
        if url.startswith("data:"):
            continue
        assert not re.match(r"^[a-z]+:|^//", url), url
        assert (ASSETS / url).is_file(), url
    # no remote fetches anywhere in the shipped code (the SVG namespace URI is not a fetch)
    text = (WEB / "index.html").read_text(encoding="utf-8") + css + _js()
    remote = [u for u in re.findall(r"https?://[^\s\"'`)<>]+", text) if u != "http://www.w3.org/2000/svg"]
    assert not remote, remote
    assert "@import" not in css


def test_csp_friendly(page):
    # app.py CSP: script-src 'self' (no inline scripts, no inline handlers, no eval)
    assert page.inline_scripts == 0
    html = (WEB / "index.html").read_text(encoding="utf-8")
    assert not re.search(r"\son[a-z]+\s*=", html), "inline event handler"
    js = _js()
    assert "eval(" not in js and "new Function" not in js
    assert ".innerHTML" not in js, "insert untrusted text with textContent only"


def test_posts_are_json_and_never_retried():
    js = (ASSETS / "console.js").read_text(encoding="utf-8")
    assert '"Content-Type": "application/json"' in js
    # every POST goes through request(); no retry loops around it
    assert js.count('method: "POST"') == 0
    assert not re.search(r"retry\s*\(", js)


def test_operator_key_not_persisted():
    js = _js()
    # the #key= exchange strips the URL and never stores the key
    assert "history.replaceState" in js
    for m in re.finditer(r"(localStorage|sessionStorage)\.setItem\(([^,]+),", js):
        assert "key" not in m.group(2).lower() or m.group(2).strip() in ("k",), m.group(0)
    assert "console.log" not in js


def test_no_colored_border_rules():
    css = (ASSETS / "console.css").read_text(encoding="utf-8")
    for m in re.finditer(r"border(?:-(?:left|right|top|bottom))?(?:-color)?\s*:\s*([^;]+);", css):
        val = m.group(1)
        assert not re.search(r"var\(--(ok|warn|bad|stop|ex-red|ex-orange)", val), m.group(0)
    assert "transition: all" not in css


def test_no_limits_in_ui():
    # the UI offers operator step choices; it never clamps or bounds motion values itself
    js = _js()
    assert not re.search(r"Math\.(min|max)\([^)]*delta", js)


@pytest.mark.skipif(NODE is None, reason="node not installed")
@pytest.mark.parametrize("name", ["console.js", "lib.js", "theme.js"])
def test_node_syntax(name):
    r = subprocess.run([NODE, "--check", str(ASSETS / name)], capture_output=True, text=True, timeout=30)
    assert r.returncode == 0, r.stderr


NODE_TESTS = r"""
const L = await import(process.argv[2]);
const out = {};
const eq = (k, v) => { out[k] = v; };
eq("angle_deg", L.angle(Math.PI / 2, "deg"));
eq("angle_rad", L.angle(-0.5, "rad"));
eq("neg_zero", L.fixed(-0.0001, 2));
eq("dash", L.angle(null));
eq("bytes", [L.bytes(512), L.bytes(2048), L.bytes(5 * 1024 * 1024), L.bytes(-1)]);
eq("duration", [L.duration(5), L.duration(65), L.duration(3725)]);
eq("age", [L.age(42.4), L.age(1500), L.age(125000)]);
eq("jaw", L.jawMm(0.044));
const r = L.quatToRpy(0, 0, Math.sin(Math.PI / 4), Math.cos(Math.PI / 4));
eq("yaw90", Math.round(r[2] * L.RAD2DEG));
const g = L.gaugeLayout(200, 10, -150, 180);
eq("gauge", [g.outside, g.value <= 1, g.value > g.refB, g.refA >= 0]);
const g2 = L.gaugeLayout(null, null, 0, 210);
eq("gauge_null", [g2.value, g2.target, g2.zero !== null]);
eq("host", ["", "192.168.1.20", "10.0.0.5", "8.8.8.8", "devbox.local", "fd00::1", "300.1.1.1"].map((h) => L.checkHost(h).ok));
eq("hashkey", [L.parseHashKey("#key=abc%2Fdef"), L.parseHashKey("#x=1&key=k1"), L.parseHashKey(""), L.parseHashKey("#other=1")]);
const c = new L.ClockSkew();
c.add(new Date(Date.UTC(2026, 0, 1, 0, 0, 10)).toUTCString(), Date.UTC(2026, 0, 1, 0, 0, 0), Date.UTC(2026, 0, 1, 0, 0, 0));
eq("skew", Math.round(c.offsetMs));
eq("rate", L.windowRate([0, 100, 200, 300, 400], 400));
eq("mode", [L.modeLabel("mujoco", false), L.modeLabel("anvil", true), L.modeLabel("mock", false)]);
eq("steps_rad", L.stepLabel(1, "rad"));
eq("topics", L.rankTopics(["/joint_states", "/cam_top/image_raw/compressed", "top", "/cam_top/image_raw/compressed"]));
eq("teleop", [L.TELEOP_KEYS.KeyQ, L.TELEOP_KEYS.KeyH, L.TELEOP_KEYS.Digit2]);
console.log(JSON.stringify(out));
"""


@pytest.mark.skipif(NODE is None, reason="node not installed")
def test_lib_helpers(tmp_path):
    script = tmp_path / "t.mjs"
    script.write_text(NODE_TESTS, encoding="utf-8")
    r = subprocess.run([NODE, str(script), (ASSETS / "lib.js").as_uri()], capture_output=True, text=True, timeout=60)
    assert r.returncode == 0, r.stderr
    o = json.loads(r.stdout.strip().splitlines()[-1])
    assert o["angle_deg"] == "90.00"
    assert o["angle_rad"] == "\u22120.5000"
    assert o["neg_zero"] == "0.00"
    assert o["dash"] == "\u2013"
    assert o["bytes"] == ["512 B", "2.0 KB", "5.0 MB", "\u2013"]
    assert o["duration"] == ["0:05", "1:05", "1:02:05"]
    assert o["age"] == ["42 ms", "1.5 s", "2 min"]
    assert abs(o["jaw"] - 88.0) < 1e-9
    assert o["yaw90"] == 90
    assert o["gauge"] == [True, True, True, True]
    assert o["gauge_null"][0] is None and o["gauge_null"][1] is None and o["gauge_null"][2] is True
    assert o["host"] == [True, True, True, False, False, True, False]
    assert o["hashkey"] == ["abc/def", "k1", None, None]
    assert o["skew"] == 10500
    assert abs(o["rate"] - 10.0) < 1e-9
    assert o["mode"] == ["Simulation \u00b7 MuJoCo twin", "Hardware \u00b7 Anvil \u00b7 Preview", "Simulation \u00b7 Mock"]
    assert o["steps_rad"] == "0.0175 rad"
    assert o["topics"] == ["/cam_top/image_raw/compressed", "/joint_states", "top"]
    assert o["teleop"] == [{"joint": 1, "dir": 1}, {"joint": 6, "dir": -1}, {"side": "right"}]
