# Acceptance evidence: the portal on simulated arms

Before the portal drives the real arms, it has to pass a scripted browser acceptance suite against simulated arms.
The suite boots the real portal, drives its console in headless Chromium (Playwright for Python), kills the portal's
own worker processes in the middle of a session, and checks what was measured, what the page showed and what was
saved to disk. This page holds the first full run on each simulated bench and a focused reconnect run on each.

This is simulation evidence only. Neither run touched the Devbox, the Anvil web app, the CAN bus, the real cameras or
the Quest, and the portal has not moved the real arms yet. The hardware backend (`anvil`) is covered by unit tests
against a fake of the Anvil web app's API, not by this suite.

## Results

| Run | Simulated bench | Checks | Time | Started (UTC) |
|---|---|---|---|---|
| First acceptance, CI mode | mock: in-process stand-in, wireframe cameras, 10 fps recording | **267 of 267 passed** | 88 s | 2026-12-12 03:41 |
| First acceptance, twin | MuJoCo twin: both arms, three rendered 640×480 cameras on the CPU, 5 fps recording | **315 of 315 passed** | 152 s | 2026-12-12 03:43 |
| Reconnect and re-arm | mock | **25 of 25 passed** | 14 s | 2026-12-12 03:48 |
| Reconnect and re-arm | MuJoCo twin | **25 of 25 passed** | 15 s | 2026-12-12 03:49 |
| Public repository, before the first push | mock, aarch64, Jane from the public path (weights fetched, `jane_lib` built from the pinned sources) | **279 of 279 passed** | 95 s | 2026-12-13 |
| Public repository, before the first push | MuJoCo twin, same machine | **303 of 303 passed** | 103 s | 2026-12-13 |

CI (`.github/workflows/ci.yml`) runs both suites on every push and pull request, after building Jane's two large files
the same way.

The two full runs used the development tree of 2026-12-12, before the portal landed on `main`. The reconnect runs used
`main` at `803a5ed` (private history). CI runs the mock suite on every push (`.github/workflows/ci.yml`).

## What each phase checks

Every check reads a measured value. The motion checks compare the arm's measured joints before and after, not the
command that was sent. Numbers below are from the MuJoCo run, with the mock run's value where it differs.

| Phase | What happens | Measured |
|---|---|---|
| boot, connected | start the portal on loopback, open the console | connected in simulation mode, initially disarmed; backend and three camera workers are children of the portal |
| cameras | watch the three camera tiles | every camera advanced 62 frames with strictly increasing sequence numbers; each JPEG decodes at 640×480 |
| controls | jog, home, gripper, Stop and Reset through the page | disarmed: jog disabled and 0.0000 rad of motion. A 10° jog of left J1 measured +0.1733 rad for +0.1745 commanded, other joints within 0.0001 rad. Home both ended within 0.0034 rad of the ready pose. Gripper closed from 0.044 to −0.006 m |
| | Stop during a Home move | latched and disarmed 0.09 s after the click; the move stopped 0.41 rad short; the arms then held within 0.0027 rad for 2 s; Reset cleared Stop and left the bench disarmed |
| chat | ask Jane a question, then ask her to move an arm | she answered both; zero motion requests and no task started |
| record-jane | record while Jane runs Supervised reach, left arm | succeeded on 2 attempts with 0 failures; hand within 2.8 and 2.9 mm of the routine's plan at the hover and return poses (0 mm on mock); left arm peaked 0.82 rad from its start and returned within 0.007 rad; right arm 0.0000 rad; 20 supervisor decisions traced (21 on mock) |
| camera-faults | SIGKILL one camera worker, then all three | each lost camera showed stale and came back within 0.84 s; the robot state and the other cameras stayed live; a jog during the restart measured correctly; the recording counted the gaps |
| backend-fault | SIGKILL the backend worker | disconnected and disarmed 0.07 s later; a new backend came up 2.0 s later with a new connection epoch (1.4 s on mock); no automatic re-arm and 0.0000 rad of replayed motion over 3 s |
| reload | jog, then reload the page at once | the jog ran exactly once; the page sent no motion; the recording and Jane's result were still shown |
| offline | take the browser offline | the controls lease lapsed and the bench disarmed 2.1 s later (2.6 s on mock); no queued command reached the bench |
| record-export | stop the recording, export from the page | 225 frames, 9 gaps saved as 10 episodes, 7.6 MB ZIP (mock: 352 frames, 3 gaps, 4 episodes). LeRobot v3.0 with three H.264 videos that decode every frame, one MCAP session per episode whose joint states match `observation.state` to 5e-8, every file matching the manifest's SHA-256 |
| portal-restart | SIGKILL the portal while it records | its workers exited with it; the restarted portal came back disarmed and not recording; the cut session was rebuilt from its journal as a complete 8-frame dataset that records the interruption; the earlier dataset was intact |
| viewports, hygiene, teardown | tablet (834 px) and phone (390 px) layouts, page errors, shutdown | no horizontal overflow, no uncaught page errors, clean stop, no process left behind |

Each SIGKILL went only to a process the suite had verified as this run's own: role from the command line, parent is
the portal, run marker in the environment, same user.

## Reconnect while armed, then re-arm

The `arm-reconnect` phase repeats what an operator does after fixing the robot connection: arm the bench, press
Reconnect backend in Setup, check the live readings, arm again and move both arms. It ran on its own against both
simulated benches.

| Step | Mock | MuJoCo twin |
|---|---|---|
| Reconnect backend while armed | accepted; a new connection epoch, disarmed | accepted; a new connection epoch, disarmed |
| Setup readings on the new connection | state stream advancing (about 81 updates/s), both arms report 6 joints and the gripper, 3 of 3 cameras live | the same (about 372 updates/s) |
| Motion before re-arming | none: 0.0000 rad over 1.5 s, no motion request sent | the same |
| Explicit Arm | required; the controls lease belongs to the new connection | the same |
| 10° jog of J1, left then right | +0.1745 rad measured on each arm, other joints 0.0000 rad | +0.1733 and +0.1734 rad, other joints within 0.0003 rad |
| Home both | within 0.0000 rad of the ready pose in 0.9 s | within 0.0011 rad in 0.9 s |


## Run it yourself

From a checkout with the `portal`, `twin` and `dev` extras, Playwright (`pip install playwright==1.66.0` then
`python -m playwright install chromium`) and Jane's two large files (`tools/portal_jane_bundle.py fetch-weights` and
`build-ext`; without them the Jane phase fails with the reason):

```bash
.venv/bin/python portal/acceptance/run.py --ci --out <out-dir>/acc-mock     # mock, about 90 s
.venv/bin/python portal/acceptance/run.py --out <out-dir>/acc-mujoco   # MuJoCo twin, about 150 s
```

Exit status 0 means every check passed. Each run writes `results.md`, `results.json`, the screenshots and the
exported datasets to its output directory. The suite only uses loopback, never the `anvil` mode, and kills only its
own verified processes. Source:
[`portal/acceptance/`](https://github.com/couplet-physical-ai/openyam-bench/tree/main/portal/acceptance).
