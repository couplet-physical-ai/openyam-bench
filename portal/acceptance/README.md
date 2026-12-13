# Portal acceptance suite

End-to-end acceptance of the operator portal (`python -m openyam_bench.portal`) in a real browser.
The separate `test_commissioning.py` starts without a config and checks an operator key, Auto Setup, the doctor,
saved camera mapping and live readings from both arms. Only a disposable loopback Anvil API is reachable from
its doctor; it does not scan the network, arm the bench or write to the vendor service.
`run.py` boots the portal as a subprocess on a fresh loopback port with a fresh state root, drives
the console in headless Chromium with sync Playwright for Python, and checks every claim the page
makes against the measured robot state from `/api/state`. Simulation only: `--mode mujoco` (the
default when run by hand) or `--mode mock` (CI). Hardware mode is refused.

```bash
# from the repository root, in an environment with the dev extra (+ twin for MuJoCo) and Playwright
python -m playwright install chromium            # once
python portal/acceptance/run.py                  # MuJoCo twin
python portal/acceptance/run.py --ci             # mock backend, CI defaults
python portal/acceptance/run.py --capture        # plus a raw WebM plate of the desktop page
python portal/acceptance/run.py --help           # --no-portal-restart, --skip PHASE, --color-scheme, --timeout-scale, ...
python -m pytest -q portal/acceptance            # self-tests and the loopback commissioning wizard
```

## What it checks

| Phase | Checked |
|---|---|
| boot | portal healthy on loopback; runtime connected; mode; initially disarmed; backend + 3 camera workers are children of the portal |
| connected | the page's `connection` indicator says connected; mode label; disarmed; three live camera images |
| cameras | per camera: API `seq` advances, the page fetches strictly advancing `x-camera-seq` frames, the `<img>` source changes, natural size = runtime size; the JPEG decodes with real content |
| controls | jog refused while disarmed; Arm through the checklist dialog; the page's heartbeat keeps the lease; jog steps measured on the right joint only; Home measured at the ready pose; gripper close/open measured; Stop in the middle of a Home move latches, disarms, holds the measured position short of the goal; Reset clears Stop and stays disarmed |
| chat | Jane answers and the reply shows in the transcript; a motion request in chat moves nothing and starts no task |
| record-jane | recording starts and advances; Jane runs the pinned task (`--jane-task`, default `reach-left`): succeeded, measured peak motion and return, other arm still, evidence (champion `files_sha` = `portal-assets/jane/MANIFEST.json`, operator-provided routine, TCP errors, start pose = measured, decisions trace) |
| camera-faults | SIGKILL of the `wrist_r` worker, then all three: stale reported, survivors and robot state unaffected, a jog still executes, verified new workers, streams and recording advance, gaps counted |
| backend-fault | SIGKILL of the backend worker while armed: disconnected, disarmed, page shows it, old cameras end, verified new backend with a new epoch, no automatic re-arm, no motion replayed, no command accepted, recording continues with a gap |
| reload | a jog right before a reload runs exactly once; nothing is replayed; recording and the last Jane result still shown; page arm status = server |
| offline | page offline while armed: it stops showing connected, the lost lease disarms, after going online no queued command reached the bench and it stays disarmed |
| record-export | stop, saved dataset, export downloaded from the page, then decoded independently: ZIP CRCs, manifest sizes + SHA-256, `index.parquet`, LeRobot v3 `info.json` / data parquet / episodes / tasks, the three MP4 videos (all frames decoded, codec, size, fps), MCAP messages per topic with header stamps = log times, JPEG size, `/joint_states` = `observation.state`; gaps split episodes, frames advance after the faults, no repeated state or camera frame (no filler, no replay), Jane's motion visible in the data |
| arm-reconnect | use Setup to reconnect while armed, verify a new disarmed epoch, live state and both joint readouts, then explicitly arm again, jog each arm and home both |
| portal-restart | SIGKILL of the portal mid-recording takes its workers down; restart: disarmed, not recording, verified new workers, the page reconnects without a reload, the interrupted session is recovered and decodes with its interruption recorded (skip with `--no-portal-restart`) |
| viewports | tablet (834x1194) and mobile (390x844): connected, live cameras, no horizontal overflow, clean screenshots |
| hygiene, teardown | no uncaught page errors; the portal stops; no process of the run is left |

## Processes it kills

Only its own. A worker pid comes from `root/workers.json`, and is signalled only after a pidfd pins
it and `/proc` shows: the worker module and role on its command line, the portal we started as its
parent, this run's random marker (`OPENYAM_ACCEPTANCE_RUN`) in its environment, the run's root as
its working directory and our uid. The portal itself is our own `Popen` child (started through a
small launcher that sets `PR_SET_PDEATHSIG`, so a crashed runner never leaves it behind). No
`pkill`, no process-group signals. Every kill is listed in `results.md`.

## Outputs

Under `portal/acceptance/out/<UTC time>-<mode>-<run>/` (or `--out`), local files only:

- `results.md` (readable), `results.json` (machine), `trace.json` (timeline: phases, checks, kills,
  the page's API requests, camera fetches, console, every state sample)
- `screenshots/` clean raw plates (`desktop-*`, `tablet-*`, `mobile-*`); `failures/` screenshots taken when a phase failed
- `datasets/` the downloaded ZIPs, decoded copies and summaries; `jane-job.json`; `portal.log`; `root/` (the portal's state)
- `playwright-trace.zip` (not with `--ci` unless `--playwright-trace`)
- with `--capture`: `capture/desktop-plate-<run>.webm`, the raw Playwright recording of the desktop
  page (1920x1080, `--dwell` seconds held after each action). Nothing is stitched or encoded here;
  cut the plate in Orb Cut Lite.

Exit status: 0 passed, 1 failed, 2 bad arguments or environment, 3 deadline exceeded (`--deadline`).

## Selectors

The page is found through the `data-testid` names in the portal contract (`connection`,
`camera-*`, `arm`, `stop`, `reset`, `jog-left-1-plus`, `home`, `record-*`, `jane-*`, `datasets`,
`export`) plus `arm-dialog`/`arm-confirm`, `arm-state`, `mode`, `jog-step`, `record-state`,
`jane-job`, `jane-transcript` and the teleop pad from `web/index.html`. All of them live in
`acc_ui.py`. The connection and arm chips are read from `data-state` (falling back to their text).

## CI

`.github/workflows/ci.yml` runs the self-tests, then `run.py --ci`. Chromium's shared libraries come from
`--apt`; Playwright is added with `uv run --with playwright==1.66.0`.
