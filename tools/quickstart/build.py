#!/usr/bin/env python3
"""Build the one-page OpenYAM bench quickstart PDF from tools/quickstart/quickstart.html.

    .venv/bin/python tools/quickstart/build.py              # fact check, then render docs/downloads/openyam-quickstart.pdf
    .venv/bin/python tools/quickstart/build.py --check      # fact check only (no browser)
    .venv/bin/python tools/quickstart/build.py --png /tmp/quickstart.png   # also write a PNG preview

Two steps:

1. Fact check. Every port, flag, command and button label the card names is looked up in the file that owns it
   (installer, ops CLI, portal CLI, portal UI, Jane catalog, anvil-web backend). If one of them moved, the build stops
   and says which, so the printed card cannot drift from the code without someone noticing.
2. Render. Headless Chromium (through Playwright) prints the page to US Letter with the
   card's own @page margins, and the build fails unless the PDF has exactly one page.

Nothing here touches the network or a robot. Big outputs (previews) belong on /data.
"""

from __future__ import annotations

import argparse
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
SOURCE = HERE / "quickstart.html"
DEFAULT_OUT = REPO / "docs" / "downloads" / "openyam-quickstart.pdf"

# (file under the repo, exact text that must appear in it, what the card relies on)
FACTS: list[tuple[str, str, str]] = [
    ("openyam_bench/server/anvil_web.py", "DEFAULT_PORT = 8026", "Anvil web app port 8026 (current stack)"),
    ("openyam_bench/portal/__main__.py", "default=8787", "portal port 8787"),
    ("openyam_bench/portal/__main__.py", 'default="127.0.0.1"', "portal binds 127.0.0.1 by default"),
    ("portal/install.sh", "--host IP", "installer --host is the robot's IP"),
    ("portal/install.sh", "--listen ADDR", "installer --listen is the portal's bind address"),
    ("portal/install.sh", "--check ", "installer read-only preflight"),
    ("portal/install.sh", 'DEFAULT_REPO="couplet-physical-ai/openyam-bench"', "GitHub fallback repository"),
    ("portal/ops/openyam-portal", "  status ", "openyam-portal status"),
    ("portal/ops/openyam-portal", "  link ", "openyam-portal link"),
    ("portal/ops/openyam-portal", "  doctor [args]", "openyam-portal doctor"),
    ("portal/ops/openyam-portal", "  logs [journalctl args]", "openyam-portal logs"),
    ("portal/ops/openyam-portal", "start | stop | restart", "openyam-portal restart"),
    ("portal/ops/openyam-portal", "jane-key set|clear|status", "openyam-portal jane-key set (Jane's optional key)"),
    ("openyam_bench/jane/routines.py", "HOVER_OFFSET = (0.05, 0.08, -0.10)",
     "reach hover pose: 5 cm forward, 8 cm inward, 10 cm down"),
    ("openyam_bench/portal/web/index.html", "Run checks", "Setup step 1 button"),
    ("openyam_bench/portal/web/index.html", "Map the cameras", "Setup step 2"),
    ("openyam_bench/portal/web/index.html", "Save mapping", "Setup step 2 button"),
    ("openyam_bench/portal/web/index.html", "Reconnect backend", "Setup step 1/2 button"),
    ("openyam_bench/portal/web/index.html", "Check the joint readings", "Setup step 3"),
    ("openyam_bench/portal/web/index.html", "Arm bench", "Setup step 4 / arm dialog button"),
    ("openyam_bench/portal/web/index.html", "Start recording", "Recording panel"),
    ("openyam_bench/portal/web/index.html", "Stop recording", "Recording panel"),
    ("openyam_bench/portal/web/index.html", "Run task", "Jane panel"),
    ("openyam_bench/portal/web/index.html", "Ask Jane", "Jane chat"),
    ("openyam_bench/portal/web/index.html", "Home both", "Home buttons"),
    ("openyam_bench/portal/web/assets/console.js", "Export ZIP", "Datasets export button"),
    ("openyam_bench/portal/controls.py", "Stop latches until ``reset``", "portal Stop latches until Reset"),
    ("openyam_bench/jane/routines.py", "Check the work area is clear", "Jane task title"),
    ("openyam_bench/jane/routines.py", "Supervised reach, left arm", "Jane task title"),
    ("openyam_bench/portal/capture.py", "LeRobotDataset v3.0", "export holds LeRobot v3"),
]

# Text the card itself must still contain, so a fact check above is not left guarding a removed line.
CARD_NEEDLES = ["8026", "127.0.0.1:8787", "--host 127.0.0.1", "--listen", "--check", "openyam-portal link",
                "couplet-physical-ai/openyam-bench", "Export ZIP", "Arm bench", "Run task", "jane-key set",
                "10 cm down, 5 cm", "couplet-physical-ai/openyam-bench/releases/latest/download/install.sh"]


def check_facts() -> list[str]:
    problems: list[str] = []
    for rel, needle, why in FACTS:
        path = REPO / rel
        try:
            text = path.read_text(encoding="utf-8")
        except OSError as e:
            problems.append(f"{rel}: cannot read ({e.strerror}); the card relies on it for: {why}")
            continue
        if needle not in text:
            problems.append(f"{rel}: no longer contains {needle!r}; the card says: {why}")
    card = SOURCE.read_text(encoding="utf-8")
    for needle in CARD_NEEDLES:
        if needle not in card:
            problems.append(f"quickstart.html: no longer mentions {needle!r}; update FACTS in build.py with it")
    return problems


def pdf_pages(data: bytes) -> int:
    """Pages in a PDF written by Chromium (page objects are plain dictionaries there)."""
    return len(re.findall(rb"/Type\s*/Page(?![a-zA-Z])", data))


def installed_chromiums() -> list[Path]:
    """Chromium builds already in Playwright's browser cache, newest first (headless shells before full builds)."""
    import os

    root = Path(os.environ.get("PLAYWRIGHT_BROWSERS_PATH") or Path.home() / ".cache" / "ms-playwright")
    found: list[tuple[int, int, Path]] = []
    for pattern, rank in (("chromium_headless_shell-*/chrome-*/chrome-headless-shell", 1), ("chromium-*/chrome-*/chrome", 0)):
        for exe in root.glob(pattern):
            rev = re.search(r"-(\d+)$", exe.parents[1].name)
            if rev and exe.is_file() and os.access(exe, os.X_OK):
                found.append((int(rev.group(1)), rank, exe))
    return [exe for _, _, exe in sorted(found, reverse=True)]


def launch(p, timeout_ms: int, chromium: Path | None):
    """Playwright's own Chromium, else ``--chromium``, else the newest Chromium already in the browser cache (a
    Playwright upgrade can expect a browser revision that was never downloaded; this avoids a download)."""
    if chromium is not None:
        return p.chromium.launch(executable_path=str(chromium), timeout=timeout_ms)
    try:
        return p.chromium.launch(timeout=timeout_ms)
    except Exception as e:
        if "Executable doesn't exist" not in str(e):
            raise
        for exe in installed_chromiums():
            try:
                browser = p.chromium.launch(executable_path=str(exe), timeout=timeout_ms)
            except Exception as why:  # noqa: BLE001
                print(f"cached Chromium {exe} did not start: {why}", file=sys.stderr)
                continue
            print(f"using cached Chromium {exe}")
            return browser
        raise RuntimeError("no Chromium found: run `playwright install chromium` or pass --chromium PATH") from e


def render(out: Path, png: Path | None, timeout_ms: int, chromium: Path | None = None) -> int:
    try:
        from playwright.sync_api import sync_playwright
    except ImportError:
        raise SystemExit("Playwright is missing: `uv pip install playwright` into the venv you run this with") from None

    url = SOURCE.as_uri()
    with sync_playwright() as p:
        browser = launch(p, timeout_ms, chromium)
        try:
            page = browser.new_page(viewport={"width": 816, "height": 1056})
            page.set_default_timeout(timeout_ms)
            page.emulate_media(media="print")
            page.goto(url, wait_until="load")
            page.evaluate("document.fonts.ready.then(() => true)")
            missing = page.evaluate(
                "Array.from(document.images).filter(i => !i.complete || i.naturalWidth === 0).map(i => i.src)")
            if missing:
                raise RuntimeError(f"images did not load: {missing}")
            fonts = page.evaluate(
                "Array.from(document.fonts).filter(f => f.family.replace(/\"/g, '') === 'Inter')"
                ".map(f => f.weight + ':' + f.status)")
            if sorted(fonts) != ["400:loaded", "700:loaded"]:
                raise RuntimeError(f"Inter did not load from fonts/: {fonts}")
            out.parent.mkdir(parents=True, exist_ok=True)
            data = page.pdf(prefer_css_page_size=True, print_background=True, tagged=True, outline=False)
            if png is not None:
                png.parent.mkdir(parents=True, exist_ok=True)
                page.emulate_media(media="screen")
                page.set_viewport_size({"width": 1000, "height": 1200})
                page.locator(".sheet").screenshot(path=str(png), scale="device")
        finally:
            browser.close()
    pages = pdf_pages(data)
    if pages != 1:
        raise RuntimeError(f"the quickstart renders to {pages} pages; it must fit on one US Letter page")
    tmp = out.with_name(f".{out.name}.tmp")
    tmp.write_bytes(data)
    tmp.replace(out)
    return len(data)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--check", action="store_true", help="fact check only; do not render")
    ap.add_argument("--out", type=Path, default=DEFAULT_OUT, help=f"PDF path (default {DEFAULT_OUT.relative_to(REPO)})")
    ap.add_argument("--png", type=Path, default=None, help="also write a screen preview PNG here (use /data)")
    ap.add_argument("--timeout", type=float, default=60.0, help="browser timeout in seconds (default 60)")
    ap.add_argument("--chromium", type=Path, default=None, help="Chromium executable to print with (default: Playwright's)")
    args = ap.parse_args(argv)

    problems = check_facts()
    if problems:
        print("quickstart fact check failed:", file=sys.stderr)
        for p in problems:
            print(f"  - {p}", file=sys.stderr)
        return 1
    print(f"fact check: {len(FACTS)} facts and {len(CARD_NEEDLES)} card lines ok")
    if args.check:
        return 0
    size = render(args.out.resolve(), args.png.resolve() if args.png else None, int(args.timeout * 1000), args.chromium)
    try:
        shown = args.out.resolve().relative_to(REPO)
    except ValueError:
        shown = args.out
    print(f"wrote {shown} (1 page, {size / 1024:.0f} KiB)")
    if args.png:
        print(f"wrote preview {args.png}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
