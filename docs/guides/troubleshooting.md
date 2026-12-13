# Troubleshooting the real bench

Symptoms, causes and fixes for the bench set up as in the [integration guide](integration.md): the Anvil Devbox
running the Anvil web app on port 8026, and the OpenYAM portal on the same Devbox at `127.0.0.1:8787`. Start with the
doctor, because most rows below begin with one of its checks.

## Start here: the guided doctor

1. Portal, Setup tab, step 1: Run checks (or Automatic, Run automatic setup).
2. From a terminal on the Devbox: `openyam-portal doctor`. It only reads, prints JSON, and never moves anything.
3. Read the first `error` line. The doctor checks in order (reach the Anvil web app, hardware not sim, both arms, the
   controller, live joint state, cameras), and later checks often fail because of an earlier one.
4. Fix that one cause, then Reconnect backend (or `openyam-portal restart` when idle) and run the checks again.

Other places to look:

| Where | What it tells you |
|---|---|
| Portal, Console, Events | each connect, doctor run, arm, stop and recording, newest last |
| `openyam-portal status` | service, health, installed release, robot host, Jane key status |
| `openyam-portal logs -n 200` | the portal's service log (it never contains the operator key) |
| `~/.local/state/openyam-portal/install.log` and `doctor-last.json` | the installer's log and its last doctor result |
| Anvil web app header (health cards: CAN, Motors, Cameras, Quest, Controller) | Anvil's own view: CAN frame rates, drive faults, camera health, Quest tracking |

When you report a problem, include the exact symptom, the doctor JSON, `openyam-portal status`, the Anvil web app and
SDK versions the doctor prints, and what the Anvil web app's header shows. Never paste the operator link or key.

## Install and service

| Symptom | Likely cause | Fix |
|---|---|---|
| `curl: (6) Could not resolve host` or a timeout on `github.com` | the Devbox has no internet access | copy `install.sh` and an archive built by `portal/ops/build-archive.sh` to the Devbox and run `bash install.sh --archive bench.tar.gz --host 127.0.0.1` |
| `curl` gets HTML, or `bash` reports a syntax error on `<!DOCTYPE` | a proxy or captive-portal page came back instead of the script | check the URL and the network |
| `archive checksum mismatch` | the archive changed while it downloaded, or a proxy altered it | run the command again; if it repeats, open an issue on the repository |
| `gh: ... 404` or `HTTP 403` from `gh api` | `gh` is not signed in, or the ref does not exist | `gh auth status`; check `--ref` |
| Installer stops at the preflight | not Linux, running as root, no systemd user manager, Python older than 3.10 without `venv`, less than 1 GB free, or another program listens on the port (the message names it) | run `bash install.sh --check` (or append `--check` to the one-liner) and fix each failed line; use a normal account; `--port N` for another port |
| `--host` refused | a host name or a public IP | pass a private IP literal, `127.0.0.1` when the portal runs on the Devbox |
| Python packages fail to download | the Devbox cannot reach PyPI | `--index-url <your package mirror>` or an offline wheels bundle, see the installer reference |
| Service stops when you log out | lingering is off | an admin runs `sudo loginctl enable-linger <user>` once |
| `openyam-portal health` says not healthy | the service failed to start | `openyam-portal logs -n 200`; the health timer restarts it after three failed probes. `openyam-portal rollback` returns to the previous release and its settings |
| `update` refuses to restart | the portal is armed, busy, recording or running Jane | finish or stop that first; `--force` overrides |

## Reaching the robot

| Doctor line or symptom | Likely cause | Fix |
|---|---|---|
| `reach: nothing Anvil answers on <host> (:8026 closed; :9090 closed)` | the Devbox computer is off, the Anvil web app is not running, or the host is wrong | switch the Devbox on (front switch); open `http://localhost:8026` on its screen; check the host in Setup step 1 (`127.0.0.1` on the Devbox itself) |
| `reach: ... :8026 open but not anvil-web` | something else listens on 8026 | check the Anvil web app's port in its Settings (the port is saved there) and give the doctor that host and port |
| The doctor finds the legacy rosbridge on 9090 | the Devbox still runs Anvil's pre-SDK software | update the Devbox to the current Anvil software with Anvil, or use the legacy path in [Switch to the real arms](real-arms.md) |
| `hardware: the Anvil web app ... runs its SIM` | Robot & control is set to Sim | in the Anvil web app, deactivate, choose Hardware in Robot & control, Activate. Use the portal's mock or MuJoCo mode for simulation |
| `target: N Anvil hosts answer on this network` (with `--scan`) | more than one Devbox on the VLAN | pass `--host <the right devbox ip>` instead of scanning |
| `scan` finds nothing from a laptop | the laptop is not on the robot VLAN | join the VLAN, or run the portal on the Devbox |

## Activate, homing and the controller

| Doctor line or symptom | Likely cause | Fix |
|---|---|---|
| `controller: the Anvil robot is down` | the robot is not activated | clear the workspace and press Activate in the Anvil web app (the homing run moves the arms), then Reconnect backend |
| `controller: the robot is not homed` | the homing run did not finish | Activate again in the Anvil web app; if the homing run stopped on a collision hold, move the arms clear first (Anvil's Robot › Error log says where) |
| `controller: Anvil's software e-stop holds the arms` | someone pressed the Anvil web app's E-stop | find out why, then Release in the Anvil web app, or Deactivate (support the arms first) |
| `controller: ... stopped on a fault` (phase `failed`) | a drive or link fault | support the arms, Deactivate (torque off in place), fix the cause, Activate |
| `controller: drive faults: ...` | a motor reports a fault | Anvil web app header, Motors card; check the arm cables at the named joint |
| `controller: CAN link down: <arm> on <interface>` | a CAN cable is loose, or a link stopped | check the cable; the Anvil web app's CAN notice offers Restart, which holds the arms and restarts the named links |
| Activate fails right away after the robot power was cut | the PCIe CAN card dropped off the bus when the motors lost power | Anvil web app header, CAN card notice: Recover (only while the robot is down; the computer sleeps about ten seconds). Otherwise reboot the Devbox with the CAN cables plugged in |
| An arm does not respond, or both arms are swapped | CAN cables were plugged in while the Devbox was on, or left and right are assigned the other way | power the Devbox off, check the cables (left arm in the left follower port), power on; swap left and right on the Anvil web app's robot page |
| One arm reads nothing at all (Anvil web app, CAN card: read and write rates 0 Hz on every motor of that arm) | the arm is on the wrong port, or its cable is unplugged | check the cable and the port. Anvil's legacy troubleshooting page gives this exact pattern for an arm on the wrong port |
| The last motors of one arm read 0 Hz, the others answer | a loose cable inside the arm | in Anvil's example, the cable at the first silent motor had come loose. Reseat it with the robot power off |
| `joint state STALE ... all with the same timestamp` | the Anvil control loop is not ticking | Anvil web app header, Controller and Loop timing cards; Deactivate and Activate |
| `arm left`/`arm right`: `lacks ...` or `no measured position from ...` | the workcell does not match the bimanual OpenYAM, or drives have not answered | Anvil web app, Robot & control: choose the build Anvil shipped; run Hardware checks |

## Cameras

| Symptom | Likely cause | Fix |
|---|---|---|
| A camera tile says Waiting for the first frame | the camera is not mapped, or not delivering | Setup step 2: map `top`, `wrist_l`, `wrist_r`, Save mapping, Reconnect backend |
| The doctor cannot map a camera on its own | two sources match the same camera equally well | map it by hand in Setup step 2, or `openyam-portal doctor --map top=<source> --fix` |
| Snow, flicker or corrupted images | Anvil known issue with the extension cables shipped with the cameras | plug each camera directly into the Devbox with one cable |
| No camera image at all in the Anvil web app ("Failed to Load") | cameras on the wrong USB ports | use the Devbox's USB card reserved for cameras; check the screw-lock connectors |
| Portal on a laptop gets no images, the Devbox screen does | the Anvil web app shows cameras only on the robot's computer (Settings, Cameras, Privacy) | run the portal on the Devbox (recommended), or change the privacy setting on the Devbox's own screen |
| `cameras: Anvil says no camera opens on this host` | the Anvil web app cannot open cameras on this machine | follow the reason it gives; check USB in the Anvil web app's Cameras settings |
| Blurry image | lens focus | Anvil web app Setup Guide, Cameras, Focus the cameras |

## Quest 3S

| Symptom | Likely cause | Fix |
|---|---|---|
| Quest teleop does nothing | the headset fell asleep | short-press the side button; keep it plugged into the Devbox |
| One arm does not follow | that controller is asleep, out of view, or switched off | hold it within 0.5 m in view of the headset and press any button except the joystick; check the Left controller and Right controller switches on the Anvil web app's Quest card |
| "A controller is not tracked" | the headset lost the controller | hold it where the headset can see it; release the trigger, then clutch in again |
| The arm will not move after a tracking loss | Anvil latches the arm until the clutch is released and tracking is steady | release the side trigger, wait, squeeze again |
| No ADB device detected | the headset was not plugged in at boot | plug in the headset and reboot the Devbox |
| No USB debugging prompt | developer mode not on | [Setting up your Quest](https://docs.anvil.bot/user-guides/setting-up-your-quest): developer team and developer mode, then accept with Always allow |
| Only one controller available | lost, broken or flat | switch the missing one off on the Quest card before Activate and teleoperate one arm |
| Quest moves nothing while the portal is armed | the policy (the portal) has the arms | Anvil web app, Teleop tab: Take over (DAgger mode), or disarm the portal first |

## Arming and motion in the portal

| Message | Cause | Fix |
|---|---|---|
| "Not armed. Confirm the physical checklist and press Arm." | the bench is disarmed | check the bench, press Arm |
| "Stopped. Press Reset, check the bench, then Arm again." | Stop latched | Reset, check, Arm |
| "Controls lease expired (no heartbeat). Disarmed: Arm again to move." | the page stopped renewing the lease (tab hidden or closed, laptop asleep, tunnel dropped) | restore the connection, check the bench, Arm |
| "The connection changed since you armed." | the backend reconnected | review the live state, Arm again |
| "Controls are armed from another page." | a second page or a reload | Arm again on the page you use |
| "No arm state yet. Wait for live joint readings." | no fresh state from the Anvil web app | wait; if it persists, run the doctor |
| "The bench rejected the ..." | the Anvil web app refused the command, for example `not_homed`, `estopped` or `nothing_driving` | fix it in the Anvil web app (Activate, Release), then try again |
| The portal shows "teleop has the arms: command taken, not applied" | the Quest took over in DAgger mode | Hand back to policy in the Anvil web app |
| "The bench did not acknowledge the ... in time" | the network or the Anvil web app is slow | press Stop if unsure; check the Devbox load and the doctor |
| "The left arm is still moving. Press again when it stops." | one jog step at a time | wait for the arm to settle |
| `403 Host not allowed` | the portal was opened under a name it does not accept | use the operator link (`127.0.0.1`) or the `--listen` IP |
| `401` or the unlock dialog keeps returning | wrong or missing operator key | `openyam-portal link`, or paste `~/.local/share/openyam-portal/operator.key` |

## Jane

| Symptom | Likely cause | Fix |
|---|---|---|
| Jane panel: not ready, a file "does not match" its pin or manifest | `portal-assets/jane` is incomplete or changed | `openyam-portal update` to reinstall the release; do not edit `portal-assets/` |
| Jane panel: "the champion's x86_64 build needs x86-64-v3" | the CPU lacks the instructions the champion's x86_64 build uses | run the portal on a machine whose CPU has them |
| Jane panel: "no jane_lib built for <platform>" | a CPU architecture the bundle has no build for | run the portal on the Devbox (x86_64), or build the extension with `tools/portal_jane_bundle.py build-ext` |
| A reach fails at once: "not started: the left arm is ... rad from Anvil's ready pose" | the reach starts only within 0.35 rad of Anvil's ready pose and never homes the arm | Home the arm in the portal, then Run task |
| A task stops with a give-up | the champion decided the stage cannot succeed (for example a hand stayed in the work area) | read the task log and Evidence; clear the area; run again |
| Chat says no language model is configured | `JANE_LLM_API` or `JANE_LLM_API_KEY` not set | `openyam-portal jane-key set`, then `openyam-portal restart` while idle; without the key, chat answers from the portal state |
| "A Jane task is running. Cancel it first." | jog, home and gripper wait for the task | Cancel task or Stop |

## Recording and export

| Symptom | Likely cause | Fix |
|---|---|---|
| Recording refuses to start, or stops early, on disk space | less than 2 GiB free | free space on the Devbox; archive or copy off old datasets |
| Recording stopped at 30 minutes | the session duration cap | start a new session |
| Many gaps, low capture rate | a camera or the robot state is stale or reconnecting | check the camera tiles and the doctor; a gap is never filled in and splits the episode |
| Dataset stuck in `saving` | the background build is still running | wait; it is verified before it shows `complete` |
| Dataset shows `recovering` after a restart | the portal is rebuilding a session interrupted by a crash or power loss | wait; the journal keeps every frame that reached the disk. Recording does not resume on its own |
| Quest demonstration recorded in the portal has a flat `action` | the portal records its own commanded targets, not the Quest's | record Quest demonstrations in the Anvil web app |
| Export ZIP fails with "missing or changed since the dataset was saved" | a file under the dataset changed on disk | do not edit dataset folders by hand; record again |
