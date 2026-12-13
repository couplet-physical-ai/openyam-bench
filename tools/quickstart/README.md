# Quickstart card (one-page PDF)

Source of `docs/downloads/openyam-quickstart.pdf` (built here, not kept in git), the printable
one-page card kept at the bench. The long form is
[`docs/guides/integration.md`](../../docs/guides/integration.md) with
[`docs/guides/troubleshooting.md`](../../docs/guides/troubleshooting.md). Change the three together.

| File | What it is |
|---|---|
| `quickstart.html` | the card's content: plain HTML, one `<section>` per step |
| `quickstart.css` | print layout: US Letter, `@page` margins, neutral greys, Inter |
| `build.py` | fact check, then render to PDF with headless Chromium and refuse anything but one page |
| `fonts/` | Inter 400 and 700 (SIL Open Font License 1.1, `fonts/OFL.txt`), a Helvetica Neue fallback |

## Build

From the repository root, in a venv with Playwright (`uv pip install playwright`; the project's extras do not
include it):

```bash
.venv/bin/python tools/quickstart/build.py            # fact check + docs/downloads/openyam-quickstart.pdf
.venv/bin/python tools/quickstart/build.py --check    # fact check only, no browser
.venv/bin/python tools/quickstart/build.py --png /tmp/quickstart.png   # plus a screen preview
```

The build uses Playwright's Chromium. If Playwright expects a browser revision that was never downloaded, it uses the
newest Chromium already in `~/.cache/ms-playwright`, or the one given with `--chromium PATH`. It needs no network and
touches no robot.

Open `quickstart.html` in a browser to preview it at print size while you edit.

## Fact check

`build.py` holds a list of facts the card relies on, each with the file that owns it: the Anvil web app port (8026) in
`openyam_bench/server/anvil_web.py`, the portal's port and bind address in `openyam_bench/portal/__main__.py`, the
installer flags in `portal/install.sh`, the `openyam-portal` subcommands in `portal/ops/openyam-portal`, the portal's
button labels in `openyam_bench/portal/web/`, and the Jane task titles and reach geometry in `openyam_bench/jane/routines.py`. When one of
them changes, the build stops and names it. Fix the card (and the integration guide), then update the list.

Vendor facts (Anvil's setup steps, the Activate sequence, the Quest buttons) cannot be checked from this repository.
They were read from docs.anvil.bot and anvil-web 2.2.0 on 2026-12-12; the card prints that date. Check them again
when Anvil ships a new anvil-web, and update the date.

## Design rules

- One US Letter page, US English, printed in black and grey. The brand color appears only in the logo.
- Sections are separated by neutral hairlines and whitespace. No colored borders, rails, outlines or tinted boxes.
- Commands are copied exactly from the guide. Long commands break with ` \` so they still paste.
- No credentials on the card. The Devbox's default password stays on Anvil's page, with the instruction to change it.
