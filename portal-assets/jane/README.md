# Jane on the OpenYAM portal: pinned assets

This directory holds what the portal needs to run Jane: the **lineage-14 champion library** and its **harness**,
copied from the frozen seed. Everything is checked against `MANIFEST.json` before it loads. The code that uses these
files is `openyam_bench/jane/`. The bundle tool is `tools/portal_jane_bundle.py`.

**Public copy.** Three files differ from the private seed: the Rust workspace's `Cargo.toml` (licence field
`Apache-2.0`, authors) and two source comments (`jl-py/src/lib.rs`, `jl-r1/src/transfer.rs`), the same edits as the
public [jane-lib](https://github.com/couplet-physical-ai/jane-lib). No code changed, but the identities change with
the bytes: this copy's library `files_sha` is **493ea8b6** (the seed's was 3c8b1959; the import name stays
`jhlib_3c8b1959`), and `sources_sha256` and the champion's file pins in `MANIFEST.json` are recomputed. The two large
files are not in git: see [Get the large files](#get-the-large-files).

## 1. What this is (provenance)

| item | identity | where it came from |
|---|---|---|
| champion library (L1, Jane's fast layer) | `files_sha` **493ea8b6** in this public copy (seed: 3c8b1959), 85 files, loaded as `jhlib_3c8b1959.library.r6` | Gate 5 rehearsal `build-inputs/seed-library`, read only, every file checked against `pins/seed-library.SHA256SUMS` (sha256 `d07f2cf0…`) |
| harness | `files_sha` **55be0610**, 4 files (`settings.json`, `skills/realtime/SKILL.md`, `skills/crystallizer/{SKILL.md,recipe.json}`) | `…/build-inputs/seed-harness`, read only, checked against `pins/seed-harness.SHA256SUMS` (`7efdf69a…`) |
| Jane's identity notes | `notes/AGENT.md`, sha256 `ce0e774d…` | jane-hegemon `5c107cd4:jane/AGENT.md`, git blob `ee075725`. This is the checkout lineage 14 ran from, and the blob is unchanged on origin/main `13332111` |
| Veil vocabulary | `notes/veil-vocabulary.txt`, sha256 `3275a9a6…` | jane-hegemon origin/main `13332111:veil/vocabulary.txt`, blob `ddd1780b` |
| x86_64 `jane_lib` | `seed-library/library/jane_lib.abi3.so`, sha256 `0104adf0…`, glibc 2.28, abi3 py310, x86-64-v3 | part of the seed, not in this repository. Where it is absent the portal uses a build from the pinned sources ([below](#get-the-large-files)) |
| checker weights | `seed-library/models/resnet18.safetensors`, sha256 `0f8bfa1e…` | torchvision's ResNet-18 (IMAGENET1K_V1, `resnet18-f37072fd.pth`) without the classifier, as safetensors; not in this repository: `tools/portal_jane_bundle.py fetch-weights` makes the identical file ([below](#get-the-large-files)) |

**Why this is the champion.** Lineage 14 seeded from library 3c8b1959 and harness 55be0610. The operator seed
override at the L14 freeze records the .so as `0104adf0`. After generation 1 the driver kept the seed as
champion `g0-jane-harness-seed` (gen 1 verdict "champion retained", best ΔO +0.002). Its first-time score was F dev
1.000 and F_ref 0.500. Sources: jane-hegemon origin/main `13332111` `lineages/lineage-14/STATUS.md` (blob `02df2423`,
commit `6f41865a`), and `build-inputs/INPUTS-REVIEW.md` sections 2–3 (sha256 `cf3b1bc8…`): seed library from
`c7270ff6` + `ne1-bridge.patch`, code gate green (build, clippy 0, 46 Rust tests, replay 94/94).

**Re-check it yourself:** `python tools/portal_jane_bundle.py verify` recomputes `files_sha` with jane-hegemon's own
recipe (`stage/round.py`) and the Rust `sources_sha256` with `night/jlbuild.py`'s recipe, and checks every file
against the manifest. Expected output: `"ok": true`, library `493ea8b6` (or `null` with `absent:
["library/jane_lib.abi3.so"]` when a local build replaces the champion's x86_64 binary), harness `55be0610`.

## Get the large files

From a checkout or an installed release (`~/.local/lib/openyam-portal/current`), with its Python:

```bash
python tools/portal_jane_bundle.py fetch-weights   # torchvision resnet18-f37072fd.pth from download.pytorch.org,
                                                   # sha256-checked, converted without torch, checked against the pin
python tools/portal_jane_bundle.py build-ext       # jane_lib from seed-library/rust into ext/<platform>/ (Rust 1.99.0)
python tools/portal_jane_bundle.py verify          # "ok": true
```

`build-ext` needs a Rust toolchain (`rustup`; the tool selects 1.99.0) and crates.io, or `--vendor DIR` offline; see
section 4 for the glibc-floor build. Restart the portal afterwards (`openyam-portal restart`).

## 2. What answers what on the portal (actual scope)

| question | who answers | input |
|---|---|---|
| Is a person's hand in the work area? (`monitor`, every 1/3 s while a task runs) | **champion**: its ResNet-18 + logistic hand checker through its bench-relative gate | the live `top` frame, plus wrist frames and the sensor block in the floor's keys |
| Is it clear again? (`hold`, every 1/3 s while the arm waits, until 2 clear votes in a row, at most 8 s) | **champion** | the live `top` frame |
| What next, after a failed attempt? (`decide`) | **champion**: failure taxonomy → recovery ladder → typed step (`RETRY_STAGE`, `REGRASP`, `REPLAN_TO_OBSERVED`, `WAIT_CLEAR`, `GIVE_UP`), or its `default_decide` when it has no answer | the routine's failure text, attempt history, sensors, frames |
| Should Jane herself be asked? | **harness** `settings.json`: the fast layer gives no answer, gives up, is unsure, or the same failure family repeats (`repeat_family_after` 2). Budget: 6 calls per job | the champion's answer |
| Jane's step when asked | **Jane** (Claude Opus 5.5 on the floor; any model you configure here, effort high, system prompt = `AGENT.md` + `skills/realtime/SKILL.md`) when a model is configured (section 6); otherwise the champion's step stands and the evidence records `skipped: no_key` | the decide state plus up to 3 JPEG frames (512 px) |
| The motion | **operator-provided bench routines** in `openyam_bench/jane/routines.py`, labeled as such in every result. Neither the champion nor Jane plans motion here | the SDK (`ik`, `move_joints`, `refresh`) |

Tasks: `clear-check` (no motion, 10 s watch), `reach-left` and `reach-right` (the arm goes from near Anvil's ready
pose to a hover pose 10 cm lower, 5 cm forward and 8 cm toward the middle, about 14 cm away, then back; each stop is checked to within
15 mm of the plan).

**Not in scope, on purpose:** Jev (the lab's vision service between the fast layer and Jane). The harness triggers
that fired on Jev's answer fire on the champion's answer instead. Also out of scope: the crystallizer skill (the
nightly library rewrite), any training, and the P4a task module (only the generic skills answer, because the
library's bridge sees these routines as family `other`). Recovery code returned by the library is not run: family
`other` gets none, and the evidence would say so if any came back.

## 3. Evidence (devbox aarch64, 2026-12-12)

- `cargo test --workspace --locked --offline` on aarch64 from the pinned sources: **46 passed, 0 failed**. This is the
  same count as the seed's x86_64 code gate, and it includes the hand-replay parity test (every monitor and hold
  answer equals the Python build's within 1e-9).
- `tests/test_portal_jane.py` (23 tests) and `tests/test_portal_jane_controls.py` (2 tests, through the portal's real
  `Controls` and `GuardedBench` with Arm, lease heartbeat and Stop) run against the real champion on the mock bench.
  The tests below use only real champion answers:
  - Monitor on live mock frames: CONTINUE, hand < 0.05, confident.
  - An unreachable hover pose gives `REGRASP` (`generic:reach/no_ik:regrasp`), then `REPLAN_TO_OBSERVED`
    (`generic:reach/no_ik:look_again`). The harness `repeat` trigger fires on attempt 2, and the job ends after 3
    attempts with no motion.
  - A stop mid-move leaves the arm in `hold` at the measured pose, with no command after it.
  - Escalation to a local stand-in gateway sends Opus 5.5 effort high, the exact system prompt and 3 frames, and
    applies Jane's typed step.

  One test uses a scripted library (marked TEST DOUBLE) to drive the pause and resume path. Synthetic frames cannot
  make the champion's hand checker see a hand: the highest P(hand) seen over 300 random scenes was 0.197.
- MuJoCo twin (in-process `MujocoBackend`, CPU rendering, 640×480):
  - `clear-check`: the champion answered 30 of 30 looks with no hand.
  - `reach-left`: succeeded. Stops were 2.9 mm and 2.7 mm from the plan, max joint error 0.006 rad, 21 champion
    answers, monitor p50 30.3 ms.
  - `reach-right`: succeeded, 2.9 mm and 2.7 mm.

  A late-start bug in the routine was found and fixed there: the cached state stream sometimes had not yet shown
  the new motion, so the routine took the move as finished. The routine now reads the state by round trip.

Champion latency on a workstation (2 CPU threads): about 30 ms per monitor on a changing frame, and 0.2 ms on an
identical frame (`reuse=exact`).

- Offline rebuild from the vendored-crates tarball, in a fresh `CARGO_HOME` with 0 downloads: built in 104.9 s at
  `-j2`. It is not byte-identical to the reference (`a2eee169…` vs `10c8d8a9…`, because build paths are embedded),
  but on 12 frames and 9 decisions its answers are equal to the reference build's, float for float. The portal
  labels such a build "a local rebuild".
- Bundle round trip: `pack` produces the asset tarball (45.5 MB) and the vendored-crates tarball (31.4 MB) with a
  `.sha256` file. `install` into an empty directory reproduces this tree exactly (`diff -r`), and `reach-left` runs
  from the installed copy.
- **Tried and failed:** loading the x86_64 build under emulation on a workstation. qemu-x86_64 8.2.2 user mode with an
  Ubuntu glibc 2.39 sysroot crashes inside qemu (`QEMU internal SIGSEGV`) before Python starts. So the x86_64
  `jane_lib` has not been loaded by this portal code on this machine. What does cover it: the seed's own x86_64 code
  gate (46 tests, replay 94/94), lineage 14's runs with this exact file, and the static checks here (sha256 pin, ELF
  machine, `build.json` sources and lock equal to the pinned Rust tree). The loader code is the same on both
  platforms. First check on the tower: `python tools/portal_jane_bundle.py verify && python -m pytest -q
  tests/test_portal_jane.py`.

## 4. Machines and dependencies

| platform | `jane_lib` used | needs |
|---|---|---|
| Linux x86_64 | the champion's own build `0104adf0` when present (it needs a CPU with x86-64-v3: AVX2, BMI2, FMA, …), else `ext/linux-x86_64/` built from the pinned sources | glibc ≥ 2.28 |
| Linux aarch64 | `ext/linux-aarch64/` built from the pinned sources | glibc ≥ 2.28 |
| any | Python ≥ 3.10 (abi3), numpy, pillow (already in the bench's dependencies); no other Python packages | the language model is optional: stdlib `urllib` |

**Build (any Linux, about 2 minutes at `-j2`, nothing heavy):**

```bash
python tools/portal_jane_bundle.py build-ext --work "${TMPDIR:-/tmp}/openyam-jane-ext" --jobs 2 --glibc 2.28 [--pin]
```

The tool copies the pinned Rust tree to scratch, uses an isolated `CARGO_HOME` and `CARGO_TARGET_DIR` under
`--work` with no rustc wrapper, and runs `cargo zigbuild --locked --offline -p jl-py --release` against the glibc
floor. This is the night's own recipe (`night/jlbuild.py`, step 1). It writes `ext/<platform>/jane_lib.abi3.so` and
`build.json`, and refuses if the sources or lock differ from the pin. It needs Rust 1.99.0, `cargo-zigbuild` and
`zig`. Drop `--glibc` to use a plain `cargo build` for this machine's glibc. Crates come from crates.io (`cargo fetch
--locked`), or, with no network, from the vendored-crates tarball: `--vendor <dir>`.

## 5. Install, verify, pack

```bash
python tools/portal_jane_bundle.py verify                         # every pin; exit 1 with the reasons
python tools/portal_jane_bundle.py install openyam-jane-l14-3c8b1959-55be0610.tar.gz   # sha256 from the .sha256 beside it
python tools/portal_jane_bundle.py pack --out DIR [--vendor VENDOR_DIR]                  # maintainers
```

For a standalone bundle, `install` checks its sha256, refuses links and absolute
or `..` members, unpacks, and verifies every pin. `OPENYAM_JANE_ASSETS=/path` points the portal at another copy
of this tree.

## 6. Language model (optional)

| variable | meaning | default |
|---|---|---|
| `JANE_LLM_API` | `openai` (OpenAI-compatible Chat Completions, `POST {base}/chat/completions`) or `anthropic` (Anthropic Messages API, `POST {base}/v1/messages`) | unset: Jane's model is off, escalations are recorded as `skipped: no_key` |
| `JANE_LLM_BASE_URL` | the API base URL | `https://api.openai.com/v1` / `https://api.anthropic.com` |
| `JANE_LLM_API_KEY` | key, read per call; never logged, stored or returned. Not needed for a local server that takes none | unset |
| `JANE_LLM_MODEL` | model id | `claude-opus-5-5` (Jane's model on the floor) |
| `JANE_LLM_EFFORT` | `high` or `xhigh` | `high`, as on the floor |

These are the same names the other Jane repositories use. Request, reply parsing and the HTTP-400 switch to the
native effort form follow jane-hegemon `floor/realtime.py`.
Timeout is 45 s per decide, and an error, timeout or unparsable reply leaves the champion's step in place.

**The Veil.** Jane is never told whether the bench is simulated. Every Jane-facing message is scrubbed and then
linted against `notes/veil-vocabulary.txt`. The portal adds file paths and its own words (`mock`, `preview`,
`champion`, …) to that list. A message that still lints is not sent, and the evidence records the words. The decide
station is always "OpenYAM bench, two arms", with the real local time. Chat sends a view built field by field, never
the raw portal state. The operator's UI and the job evidence keep honest labels (`evidence.simulated`,
`evidence.backend`, champion versus operator routine), and those are never sent to the model.

## 7. Decisions

1. **No Jev.** Jev is a separate lab service and not part of the champion or harness. The harness triggers keep
   their meaning, with the champion's answer in Jev's place (`openyam_bench/jane/harness.py`, `decide_trigger`).
2. **Monitor answers apply through the supervisor's own gates** (jev supervisor DEFAULTS: pause at P(PAUSE) ≥ 0.5 and
   hand ≥ 0.65, a clear vote below 0.3, 2 clear votes, 8 s hold, 3 attempts per stage).
3. **A missing hold answer is not treated as clear.** The floor's L2-off path read it as clear, but the portal never
   resumes motion on a missing reading.
4. **Routines never home an arm.** A reach starts only within 0.35 rad of Anvil's ready pose, and otherwise says
   "not started … home it". The routine adds no joint, velocity or effort limit, clamp, workspace bound or rate limit:
   0.5 rad/s is the routine's planned speed, and 15 mm is its success check.
5. **The pinned binaries are not in git.** The weights are re-made byte for byte from torchvision's published file;
   the library is rebuilt from the pinned sources, and the portal accepts a build only when its `build.json` names
   those sources and that `Cargo.lock`. Local builds stay outside git.
6. **The aarch64 build is pinned to glibc 2.28** (like the champion's x86_64 build), so it loads on older aarch64
   systems too.

## 8. Failure and stop states (what the operator sees)

| state | `identity().ready` / task result | detail starts with |
|---|---|---|
| payload not installed | not ready; tasks unavailable | `Jane is not available: library 493ea8b6: 1 missing (first: models/resnet18.safetensors)` |
| a file changed | not ready | `… 1 changed (first: …)` |
| no build for this platform | not ready | `no jane_lib built for linux-…: run tools/portal_jane_bundle.py build-ext` |
| x86_64 CPU without v3 | not ready | `the champion's x86_64 build needs x86-64-v3 (this CPU lacks …)` |
| extension does not import | not ready (final for the process) | `jane_lib does not load here: …` |
| arm not near ready pose | failed, nothing moved | `not started: the left arm is … rad from Anvil's ready pose` |
| no fresh top frame at start or for ~1 s during a move | failed, the motion is cancelled and the arm holds | `not started: no fresh top camera frame` / `the top camera stopped sending fresh frames` (an attempt failure, which the champion then decides on) |
| hand stays more than 8 s | the attempt fails with the arm held where it paused; the champion then decides (retry from the measured pose or give up) | `a person's hand stayed in the work area` |
| champion or Jane says GIVE_UP | failed, the arm holds | `champion gave up after attempt n` / `jane gave up …` |
| 3 failed attempts at one stage | failed, the arm holds | `… failed 3 times (the supervisor's max_attempts)` |
| operator stop or cancel | failed with `evidence.cancelled` (the portal shows the job as cancelled); the motion is cancelled within about 50 ms and nothing is sent after it | `stopped by the operator during …` or `Task cancelled: …; Jane sent no further commands` |
| lease lost or connection changed (portal controls) | failed with `evidence.cancelled`; the controls layer has already stopped the arm | `Task cancelled: …; Jane sent no further commands` |
| SDK or connection error | failed, never raised into the worker | `the job failed: …` |
| language model unset, budget used, error, or Veil hit | the champion's step applies | evidence `harness.skipped` = `no_key` / `budget` / `veil`, or `harness.error` |

The software stop is the portal's controls layer. It is not a safety-rated emergency stop.
