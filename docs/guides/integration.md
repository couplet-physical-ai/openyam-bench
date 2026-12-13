# Bring up the real bench: unbox to first motion, Jane and recording

This guide takes the Anvil OpenYAM Quest Teleop Kit from sealed boxes to a first portal motion, a Jane task and an
exported dataset. It is written for the person who sets up the bench and operates it the first time. The one-page
version for the bench is the quickstart card, built by `tools/quickstart/build.py`. When something goes
wrong, go to [Troubleshooting](troubleshooting.md).

Status, 2026-12-12: checked against Anvil's documentation on docs.anvil.bot, `anvil-web` 2.2.0 and `anvil-robotics`
2.2.0 (both released on PyPI on 2026-12-11), and the portal code in this repository. The portal passed its browser
acceptance suite on simulated arms ([Acceptance evidence](acceptance.md)). It has not run on our Devbox or moved the
real arms yet, so record what differs on the bench and fix this page.

## The short version

1. Plug in. Rack and clamp the arms, plug the CAN cables, the three cameras and the Quest into the Devbox (the tower),
   then power it on ([sections 1 and 2](#1-rack-the-robot-lift-base-bracket-and-arms)).
2. Join the robot VLAN. Put the Devbox on a private robot VLAN with a reserved IP address
   ([section 3](#3-network-and-access)).
3. Run one command on the Devbox, as a normal user:

    ```bash
    curl -fsSL https://github.com/couplet-physical-ai/openyam-bench/releases/latest/download/install.sh | bash -s -- --host 127.0.0.1
    ```

4. Open the portal. Bring the robot up in the Anvil web app (Activate: the arms move), then open the operator link the
   installer printed and follow its Setup tab ([sections 6 and 7](#6-vendor-bring-up-in-the-anvil-web-app)).

To see the console before the kit is cabled, run the same portal on the MuJoCo twin on any machine:
`python -m openyam_bench.portal --mode mujoco` (simulation only, no hardware).

## The pieces and who owns them

| Piece | Runs on | Address | Owner | What it does |
|---|---|---|---|---|
| Anvil web app (`anvil-web`) on the Anvil SDK (`anvil-robotics`) | the Devbox | `http://<devbox-ip>:8026`, every interface, no login | Anvil | Setup Guide, Activate and homing, Quest teleop, Anvil's E-stop, Anvil's recorder |
| OpenYAM portal (`python -m openyam_bench.portal`, systemd user service `openyam-portal`) | the Devbox (recommended) | `http://127.0.0.1:8787`, operator key | us | doctor, camera mapping, arming, jog and home, Jane tasks, recording and export |
| Legacy Anvil ROS 2 stack (rosbridge) | Devboxes still on Anvil's pre-SDK software | `ws://<devbox-ip>:9090` | Anvil | only the old `yam.connect("anvil://...")` path uses it, see [Switch to the real arms](real-arms.md) |

The Devbox is the tower next to the bench (Anvil Devbox 2.0). The portal never imports or installs Anvil's SDK. It
talks to the Anvil web app through its REST and WebSocket API on port 8026, which Anvil documents as the API "that
powers the Web App" for your own services
([Anvil SDK architecture overview](https://docs.anvil.bot/products/anvil-sdk/architecture-overview)).

Anvil's software changed in late November 2026. Anvil now files the ROS 2 stack, `anvil-loader` and the
`localhost:3000` web app under "Legacy Software Reference". Port 8026 is current and port 9090 is legacy. Pages in this
site that still describe port 9090 say so at the top.

## Before you start

- People. Two people to lift the lift base, the bracket and the Devbox. During every first motion, one person
  operates and a second person stands at the Devbox's red robot power switch.
- Tools. Several C-clamps and a hex key set. Anvil links the ones it uses on its
  [OpenYAM setup page](https://docs.anvil.bot/user-guides/setting-up-the-anvil-openyam).
- Network. Ask IT for a port on a private robot VLAN, with a reserved IP address for the Devbox, before the box goes
  on any network. See [Network and access](#3-network-and-access).
- Accounts. A Meta account with a developer team, if Anvil did not set up the Quest already. For the GitHub install
  path, read access to `couplet-physical-ai/openyam-bench` (`gh auth login`).
- Vendor pages. Keep these open:
  [Setting up the Anvil OpenYAM](https://docs.anvil.bot/user-guides/setting-up-the-anvil-openyam),
  [Anvil Devbox](https://docs.anvil.bot/products/anvil-devbox) and
  [Setting up your Quest](https://docs.anvil.bot/user-guides/setting-up-your-quest).

Anvil warns that its stack does not work with other open-source control and teleoperation software (Enactic,
LeRobot), because those tools can recalibrate motor positions. Do not run them against these arms, and contact Anvil
before you recalibrate anything ([Setting up the Anvil Devbox](https://docs.anvil.bot/setting-up-the-anvil-devbox)).

## 1. Rack the robot: lift base, bracket and arms

Our order includes the Wheeled Lift Base, which holds the bimanual bracket on its top plate and the Devbox on its base
plate. Anvil publishes no setup page for the lift base, and the lift dimensions on
[our kit page](../reference/hardware/kit.md) are estimates from photos and shop text. Steps 1 to 6 come from Anvil's
OpenYAM setup page and the Mechanical setup step of the Anvil web app's Setup Guide. Step 7 is our operating rule.

1. Unbox and check everything against the order. Anvil notes that exact contents vary by order.
2. Lay out the bracket. It ships as two pieces: the rectangular aluminum frame that holds the arms, and the camera bar.
3. Mount both arms on the frame. Lay each OpenYAM base plate along the frame, grippers facing the lower bar (the side
   without the L connectors). Bolt each base plate through its two holes per side into the pre-installed M6 T-slot
   nuts with the included M6x10 screws. Slide both arms to the outer edges, next to the handles, before you tighten.
4. Add the camera bar and the top camera. Slide the camera bar over the L connectors and tighten the set screws.
   Fasten the camera module to the mount at the top of the bar with its two M3x6 screws, then plug in and tighten the
   screw-lock cable. Do not over-tighten the camera screws, because that can damage the camera.
5. Orient the arms. Anvil's two sources describe the engraved arrow differently. The setup page says the arrow points
   to the right of the workspace for OpenYAMs ordered after 2026-10-05, and forward for older ones. The web app's
   bimanual Setup Guide says that, standing behind the frame, both arrows point to your left, the same way and not
   mirrored. Follow the photos in the Setup Guide on the Devbox, and record what you see on the bench here.
6. Clamp the whole assembly to the lift base top plate (or a table) with several C-clamps. Anvil calls this critical:
   the arms can tip the assembly when they move.
7. Put the Devbox on the lift base. Change the lift height only while the robot is deactivated, and never while the
   arms are under power.

Fasten each wrist camera the same way: Anvil's setup page says the camera mount on the robot is already in place, and
the module goes on with its two M3x6 screws, then the screw-lock cable.

## 2. Cameras, CAN and power

Plug in everything before anything is switched on.

| Connection | Where | Source and notes |
|---|---|---|
| Arm CAN cables | the orange Robot CAN ports on the Devbox: left arm in the left follower port, right arm in the right follower port | Anvil: plug the CAN cables in before you turn on the Devbox. Plugging in while it is on can disable the CAN interfaces until you reboot. Devbox 2.0 assigns left and right on first bring-up for arms shipped after 2026-08-26, and the assignment can be swapped on the web app's robot page. Arms shipped earlier need the follower ports. Using the follower ports works for both |
| Three camera modules (top, left wrist, right wrist) | directly into the Devbox, no extension cables | Anvil known issue: the extension cables shipped with the cameras can cause snow or flicker. The Devbox's 4-port USB 3.0 card in PCIe slot 1 is reserved for camera streams. The cameras are screw-lock USB 2.0, Sony IMX678, 60 fps at up to 1080p ([camera module](https://docs.anvil.bot/products/60-fps-camera-module)) |
| Quest 3S headset | any free Devbox USB port, before the Devbox boots | Anvil: if the system reports no ADB device, reboot with the headset plugged in before boot. Keep it plugged in, which also keeps it awake |
| Keyboard USB adapter | any free USB port | |
| Devbox power | both power cables into wall sockets | Devbox input is 100 to 120 VAC (standard) or 200 to 240 VAC (on request) ([Anvil Devbox](https://docs.anvil.bot/products/anvil-devbox)) |

The robot and the computer have separate power. The large red switch on the back of the Devbox powers the robot (Anvil:
"The red switch cuts every motor. Keep it where you can hit it."). The switch on the front powers the computer. Turn
on both. Anvil documents no order between the two switches.

The red switch is the bench's hardware stop. The software stops in the Anvil web app and the portal are not
safety-rated. See [Stops and recovery](#11-stops-and-recovery).

## 3. Network and access

Keep the Devbox on a private robot VLAN that only authorized operator machines can join. The Anvil web app listens on
every interface at port 8026 and has no login (anvil-web 2.2.0 source: `HOST = "0.0.0.0"`, no authentication), so
anyone who can reach port 8026 can activate and drive the arms. Never put the Devbox on a guest or office-wide network,
and never forward or expose port 8026 or the portal port to the internet.

- Ask IT to reserve the Devbox's IP address. The portal's doctor and installer accept only private, loopback,
  link-local or CGNAT IP literals as the robot host. They refuse public addresses and host names.
- Change the Devbox's default login password before the box joins any network. Anvil publishes the default account on
  its [Devbox page](https://docs.anvil.bot/products/anvil-devbox), and the workcell expects that account (`anvil`) to
  stay. Do not copy the password into tickets, chat or this repository.
- Recommended access: the portal listens only on `127.0.0.1` on the Devbox. Use it from the Devbox's own screen, or
  from an authorized laptop through an SSH tunnel.
- Optional VLAN-wide access: install with `--listen <devbox-private-ip>`. The portal then serves plain HTTP on the
  VLAN, and every request needs the operator key. Plain HTTP means the key (when the page signs in) and the session
  cookie (on every request after that) cross the VLAN unencrypted: anyone who can capture traffic on that network can
  take them and arm the bench. Use `--listen` only on an isolated robot VLAN, and prefer the SSH tunnel below, which
  encrypts everything and keeps the portal on `127.0.0.1`.

### Operator key

The portal's operator key is a random secret scoped to one portal. The installer creates it in
`~/.local/share/openyam-portal/operator.key` (mode 0600) and prints the operator link
`http://127.0.0.1:8787/#key=...` once, to the terminal. The page exchanges the key for an HttpOnly, same-site cookie.
The key never goes to the service log, the unit files or `install.log`. Print the link again with
`openyam-portal link`. Treat the link like a password: anyone with it can arm the bench.

### SSH tunnel with a scoped key

Give each operator laptop its own SSH key that can only forward the portal port. On the Devbox, add one line per
laptop to `~/.ssh/authorized_keys` of the account that runs the portal:

```text
restrict,port-forwarding,permitopen="127.0.0.1:8787" ssh-ed25519 AAAA... operator-laptop-name
```

`restrict` turns off the shell, PTY and agent and X11 forwarding. `port-forwarding` then turns back on local
forwarding, and `permitopen` limits it to the portal. These are standard OpenSSH `authorized_keys` options. On the
laptop:

```bash
ssh -N -o BatchMode=yes -o ConnectTimeout=10 -L 8787:127.0.0.1:8787 <user>@<devbox-ip>
```

Then open the operator link from `openyam-portal link` in the laptop's browser. Write `127.0.0.1` in the tunnel, not
`localhost`, because `permitopen` matches the text the client asks for. Remove the line from `authorized_keys` to
revoke a laptop.

## 4. Install the portal on the Devbox

Run the installer on the Devbox, in a terminal of a normal (non-root) account. `--host 127.0.0.1` tells the portal
that the Anvil web app is on the same machine.

The one command:

```bash
curl -fsSL https://github.com/couplet-physical-ai/openyam-bench/releases/latest/download/install.sh | bash -s -- --host 127.0.0.1
```

This installs the latest GitHub Release: the installer downloads its `bench.tar.gz` and refuses it unless its
SHA-256 matches the release's `bench.tar.gz.sha256` (`--release v0.1.0` pins a release). To install without
internet access, build the bundle with `portal/ops/build-archive.sh --out DIR`, copy `install.sh`,
`bench.tar.gz` and `bench.tar.gz.sha256` to the Devbox and run `bash install.sh --archive bench.tar.gz --host
127.0.0.1`; the installer refuses an archive whose SHA-256 does not match. The Devbox needs PyPI or a package mirror
(`--index-url`).

Jane's compiled library (`jane_lib.abi3.so`) and her checker's ResNet-18 weights are not in the repository or the
release archive. Get them once on the Devbox, from the installed release (the build needs a Rust toolchain,
`rustup`):

```bash
cd ~/.local/lib/openyam-portal/current
.venv/bin/python tools/portal_jane_bundle.py fetch-weights   # download.pytorch.org, sha256-checked
.venv/bin/python tools/portal_jane_bundle.py build-ext       # jane_lib from the pinned Rust sources
openyam-portal restart
```

Without them the portal runs and Jane's tasks say which files are missing ([details](https://github.com/couplet-physical-ai/openyam-bench/blob/main/portal-assets/jane/README.md)).

Useful flags (all from `install.sh --help`):

| Flag | Use |
|---|---|
| `--check` | run the read-only preflight and exit |
| `--dry-run` | print the plan, the unit files and the config, and change nothing |
| `--listen <devbox-private-ip>` | serve the portal on the VLAN instead of `127.0.0.1` (operator key required) |
| `--port N` | portal port, default 8787 |
| `--index-url URL` | a Python package mirror, when the Devbox cannot reach PyPI |
| `--scan` | let the doctor scan the local network for the robot, when the portal is not on the Devbox |
| `--skip-doctor` | skip the read-only doctor at the end |

`--host` is where the Anvil web app runs (the robot). `--listen` is the address the portal itself binds to. If you run
the portal on another Linux machine on the VLAN instead of the Devbox, pass `--host <devbox-private-ip>` there.

What the installer does:

- Installs a `systemd --user` service `openyam-portal.service` that runs
  `python -m openyam_bench.portal --mode anvil --host 127.0.0.1 --port 8787` with the operator key, plus a health
  timer `openyam-portal-health.timer` that restarts the service after three failed `/healthz` probes.
- Puts code in `~/.local/lib/openyam-portal` (atomic releases, keeps three, rolls back on its own if the new release is
  not healthy) and data in `~/.local/share/openyam-portal` (`operator.key`, `bench.json`, `datasets/`). Updates and
  uninstall never touch the data.
- Runs the read-only doctor and saves its result to `~/.local/state/openyam-portal/doctor-last.json`.
- Never commands motion, never starts or stops Anvil processes, never changes the network, and scans only with `--scan`.

Prerequisites: Linux with systemd, a normal user account, Python 3.10 or newer with `venv` (or `uv`), `curl`, `tar`,
`sha256sum`, `flock`, about 1.5 GB free, and PyPI or an internal index. If polkit refuses lingering, the installer
prints the one admin command to run (`sudo loginctl enable-linger <user>`); without lingering the service stops at
logout.

Day-to-day commands (`~/.local/bin/openyam-portal`):

| Command | What it does |
|---|---|
| `openyam-portal status` | service state, health, current and previous release, robot host, Jane key status |
| `openyam-portal link` | print the operator link (it carries the operator key) |
| `openyam-portal logs -n 200` | service log; `logs -f` follows it |
| `openyam-portal doctor` | read-only doctor against the saved `bench.json`; add `--fix` to save its result |
| `openyam-portal restart` | restart the service (disarms the bench) |
| `openyam-portal update` | install the newest source; refuses while armed, busy, recording or running Jane, unless `--force`. All or nothing: if the new release fails its health check, code, settings and units go back as they were |
| `openyam-portal rollback` | switch back to the previous release, with the port, mode and source it was installed with |
| `openyam-portal jane-key set` | store Jane's model API key, `JANE_LLM_API_KEY` (read from stdin, never echoed) |
| `openyam-portal uninstall` | remove the service and code, keep recordings, key and config |

## 5. Set up the Quest 3S

Anvil may have set up the headset before shipping. If not, follow
[Setting up your Quest](https://docs.anvil.bot/user-guides/setting-up-your-quest): Meta's first-time setup with the
Meta Horizon app, a Meta developer team (two-factor authentication), developer mode (up to step 6 of Meta's
instructions), then plug the headset into the Devbox, boot it, and accept the USB debugging prompt in the headset
with "Always allow". The Devbox installs and updates the teleop app on the headset.

From Anvil's [Quest Teleop Kit](https://docs.anvil.bot/products/quest-teleop-kit) page: the headset connects to the
Devbox over USB (TCP over an ADB bridge), the controllers over Bluetooth with a 15 ft range, poses arrive at 90 Hz per
controller, and controller batteries last 8 to 15 hours.

How the Quest drives (anvil-robotics 2.2.0 `QuestConfig` and anvil-web 2.2.0):

- Each controller's side trigger is the clutch. An arm follows its controller only while that trigger is squeezed.
  Released, the arm holds its last target. After the homing run nothing moves until you clutch in.
- After a tracking loss, the arm refuses to move until you release the clutch and the headset tracks the controller
  again without a break.
- Default buttons: left Y returns to the home pose, right A starts a recording, right B stops it as a success, and the
  thumbsticks scale the reach. They are configurable in the Anvil web app under Settings, Control, Quest, so check
  them on your box.

### One controller

To teleoperate with a single controller, or with one controller missing or flat, switch the other one off. In the
Anvil web app, open the Quest card in the header. Its dialog has a Left controller switch and a Right controller
switch. A controller that is switched off drives nothing, however far its trigger is squeezed. Switch it off before
Activate, so it can never take an arm. Its arm then holds while the other arm is driven. When you switch a controller
back on with its trigger squeezed, it clutches in from where the arm stands.

If a controller fell asleep (often after being put down on a table), hold it within 0.5 m of the headset and in view,
and press any button except the joystick. If the headset fell asleep, short-press its side button
([Anvil Quest troubleshooting](https://docs.anvil.bot/legacy-software-reference/troubleshooting/quest-teleoperation)).

## 6. Vendor bring-up in the Anvil web app

Open `http://localhost:8026` on the Devbox screen, or `http://<devbox-ip>:8026` from a machine on the VLAN. On first
launch the Setup Guide opens. It has six steps: Connect to the internet, Robot & control, Mechanical setup, Cameras,
Hardware checks and Ready.

1. Robot & control. Choose the OpenYAM bimanual build Anvil shipped, the Hardware source (not Sim), and the control:
   - For the portal, Jane and Quest together: Deploy a policy, with DAgger switched on and Intervene with set to
     Quest teleop. The Teleop tab of the Command Center then shows Take over and Hand back to policy.
   - For Quest teleop alone: Quest teleop.
2. Mechanical setup. Check the steps from section 1 against the photos, including the arrow direction.
3. Cameras. Check that the three cameras stream and focus them.
4. Hardware checks. Fix every failed line before you continue.
5. Clear the workspace. Everyone stays out of the arms' reach, and one person stands at the red power switch.
6. Press Activate on the Command Center. It runs three steps: "Activating…" brings the robot up and turns on the
   torque, which moves nothing. "Homing…" runs Anvil's homing run, and the arms move to the home pose. "Getting ready…"
   attaches the Quest or hands the arms to the policy, depending on the mode.

While the robot is up, the same button reads "Return to home pose", which moves the arms. Deactivate takes the arms back
to rest and then turns the torque off, which also moves them. After a fault or an E-stop, Deactivate turns the torque
off where the arms stand, with no return to rest. Support the arms first.

The portal never activates, homes, dehomes, deactivates, E-stops or releases the robot. Those stay with the operator,
in the Anvil web app.

### What moves the arms, and what lets them drop

| Action | Where | What the arms do |
|---|---|---|
| Activate | Anvil web app | torque on, then Anvil's homing run: **the arms move** to the home pose |
| Return to home pose (the same button while up), Quest left Y | Anvil web app, Quest | the arms move to the home pose |
| Deactivate, normal | Anvil web app | the arms move back to rest, then the torque goes off |
| Deactivate after a fault or an E-stop | Anvil web app | the torque goes off where the arms stand: **the arms sag or fall** under gravity. Support them first |
| Red robot power switch | Devbox, back | every motor loses power at once, with no return to rest: **the arms sag or fall** |
| Home, Home both | portal | a planned move to the ready pose at a 0.5 rad/s peak joint speed |
| Jog | portal | one joint, one step per key press, at most 0.5 rad |
| Supervised reach (`reach-left`, `reach-right`) | portal, Jane | the hand descends 10 cm toward the bench, see [Jane on the bench](#10-jane-on-the-bench) |

Before you cut the robot power or Deactivate after a fault, keep hands and objects out from under the arms and
grippers.

## 7. First connection and the guided doctor

Open the operator link (`openyam-portal link`) in the Devbox browser, or on the laptop through the tunnel. If the page
asks for the key, paste the contents of `~/.local/share/openyam-portal/operator.key` into Unlock the operator console.

The portal has two tabs, Console and Setup. Setup brings the bench online in four steps. Choose Guided or Automatic.

| Step | What you do | What the portal does |
|---|---|---|
| 1. Reach the robot | Leave Robot host empty to use the host in `bench.json`, or enter the Devbox's private IP. Press Run checks | runs the doctor: finds the Anvil web app on 8026 (or the legacy rosbridge on 9090), checks both arms, the controller and the cameras. Reconnect backend restarts the robot connection |
| 2. Map the cameras | Pick the source for Pole camera (`top`), Left wrist (`wrist_l`) and Right wrist (`wrist_r`). Save mapping, then Reconnect backend | writes `bench.json` |
| 3. Check the joint readings | Compare both arms on screen with the physical arms, pose and gripper opening, and tick the check | shows live measured values; nothing moves |
| 4. Physical controls and arming | Confirm the hardware stop is within reach. Press Arm bench | arms the controls for this connection |

Automatic setup runs the doctor against the host you give, applies its camera mapping when it is unambiguous,
reconnects and checks the live joint readings. It never moves the arms and never arms the bench, and you confirm the
checklist at the end.

The same doctor runs from a terminal and only reads:

```bash
openyam-portal doctor                       # against the saved bench.json, JSON output
openyam-portal doctor --host 127.0.0.1 --fix  # save the target and the camera mapping when they are valid
```

Each check is `ok`, `warn` or `error`. `ready` is true when both arms are measured, the joint state is live, the
controller passes, all three cameras are live and no check is an error:

| Check | Passes when |
|---|---|
| `reach`, `anvil-web` | the Anvil web app answers at the host (its version and the SDK version are shown) |
| `hardware` | the Anvil web app drives the hardware, not its sim |
| `arm left`, `arm right` | each follower arm has `joint_1` to `joint_6` and `gripper`, all measured |
| `controller` | the robot is up and homed, has no drive faults, no CAN link down and Anvil's joint controller |
| `joint state` | the Anvil control loop streams new joint samples (a frozen timestamp reads as stale) |
| `teleop` (warn) | a teleop driver has the arms; the portal's first command hands them to the policy |
| `cameras`, `mapping`, `camera top`, `camera wrist_l`, `camera wrist_r` | `top`, `wrist_l` and `wrist_r` are mapped and deliver new frames |
| `config`, `local hardware` | the saved `bench.json` is valid; on the Devbox itself, its own CAN and cameras are seen |
| `target`, `scan` | the host is a valid private IP; with `--scan`, exactly one Anvil host answers |

## 8. First motion through the portal

Before you arm, check:

- The workspace is clear and nobody is within the arms' reach.
- A second person stands at the red robot power switch.
- The Anvil web app shows the robot up and homed, in a mode that includes the policy.
- The portal shows Connected, both arms and the three cameras live.

Then:

1. Press Arm, confirm in the dialog. Arming holds for this connection only. A reconnect, a lost connection or a portal
   restart disarms, and nothing re-arms or homes on its own. The page renews a controls lease about once a second;
   if it lapses (about 3 s), motion stops, a running Jane task is cancelled and the bench disarms.
2. Jog one joint. Pick a small Step, click the keyboard pad (or press Tab to focus it), choose the arm with 1 (left)
   or 2 (right), and press one key once. Q W E R T Y move joints 1 to 6 up, A S D F G H move them down. One step per
   press; holding a key does not repeat. Watch the arm, then jog back.
3. Open and close the gripper with O and C.
4. Press Home on one arm, then Home both. The portal's Home is a planned move to the ready pose. It is not Anvil's
   homing run, which happens only in the Anvil web app.

Stop (Esc) works at any time. See [Stops and recovery](#11-stops-and-recovery).

On the first command, the portal hands the arms to the policy in the Anvil web app (`PUT /api/v1/driving {"by":
"policy"}`). The arms hold during the handoff and nothing moves. Anvil refuses the handoff until the robot is
activated and homed.

The portal's jog step size and speeds are settings of its controls layer. The server, the backends and the models
add no joint, velocity or effort limits, no workspace bounds, no rate limits and no e-stop latches (see
[Conventions and NO LIMITS](../reference/conventions.md)). Anvil's stack keeps its own limits on its side.

## 9. Policy handoff between the portal, Jane and the Quest

The Anvil web app decides who drives the arms: teleop (the Quest) or the policy. The portal and Jane both reach the
arms as the policy.

| You want | Do this | What happens |
|---|---|---|
| The portal or Jane moves the arms | Activate in a mode with the policy, then Arm in the portal | the first portal command hands the arms to the policy; they hold, then move |
| Correct by hand with the Quest | Anvil web app, Command Center, Teleop tab: Take over | the arms hold; the Quest drives once its clutch closes again. Portal commands are taken but not applied, and the portal shows that note |
| Give the arms back | Hand back to policy (same button) | the arms hold until the next portal command |
| Long Quest session | Disarm the portal first, then Take over | nothing from the portal competes |

Run one policy client at a time. While the portal is armed, do not run your own Anvil SDK script or deploy another
policy against the same Devbox. To deploy your own model, disarm the portal and follow Anvil's
[Train & Deploy Policies](https://docs.anvil.bot/user-guides/train-and-deploy-policies-on-anvil-sdk) guide.

## 10. Jane on the bench

Jane is the lineage-14 champion library with its harness, answering live on the bench. The Jane panel shows which
build answers (library `jhlib_3c8b1959.library.r6`, harness `55be0610`, the CPU build and whether a language model is
configured) under Build details.

| Task | Motion | What it does |
|---|---|---|
| Check the work area is clear (`clear-check`) | none | the champion's hand checker looks at the live top camera every 1/3 s for 10 s; a sure hand holds the check until it leaves. Succeeds when the champion is sure the area is clear at the end |
| Supervised reach, left arm (`reach-left`) | left arm | an operator-provided routine moves the hand from near the ready pose to a hover pose 5 cm forward, 8 cm toward the middle and 10 cm down, then back, at a 0.5 rad/s peak joint speed. The champion pauses the arm while a hand is in the work area, and after a failed attempt decides the next step (wait until clear, retry, re-plan, or give up) |
| Supervised reach, right arm (`reach-right`) | right arm | the same on the right arm |

Run a task: arm the bench, Home the arm, choose the task, press Run task. Cancel task or Stop ends it. Watch the log
and the Evidence the task returns. Start with `clear-check`, then one reach.

The reach's hover pose comes from the twin's kinematics, and the reach has only run on simulated arms. Before the
first reach on the real bench, check that the space 10 cm below and in front of each gripper is empty and that
nothing on the table reaches that high. Keep the second person at the red switch.

What Jane does not do:

- She does not invent motion. Each reach is a scripted routine in `openyam_bench/jane/routines.py`, labeled as
  operator-provided in every result. The champion decides about hands and recovery, not the path.
- She does not home. A reach starts only when the arm is near Anvil's ready pose, so press Home first.
- She does not pick and place: the routines have no grasp perception.
- She never moves from chat. Ask Jane answers questions about the bench state and her last job.
- She moves only while the bench is armed and only through Run task. Every command passes the same gate as an operator
  command, so a Stop, a cancel, a lost lease or a disconnect stops the task's next command.

Jane's language model is optional. Without it, the champion still supervises every task, chat answers from the
portal state by fixed rules and says so, and decisions the harness is unsure about are recorded instead of being
escalated. To turn it on, name the API and model in `~/.config/openyam-portal/secrets.env` (`JANE_LLM_API=openai`
for any OpenAI-compatible Chat Completions endpoint, `anthropic` for the Anthropic Messages API; `JANE_LLM_MODEL`;
`JANE_LLM_BASE_URL` for anything but the provider's public endpoint), store the key, then restart while the arms are
idle (all variables: [`portal/ops/README.md`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/portal/ops/README.md#janes-language-model)):

```bash
printf 'JANE_LLM_API=anthropic\nJANE_LLM_MODEL=claude-opus-5-5\n' >>~/.config/openyam-portal/secrets.env
openyam-portal jane-key set      # asks for the key with hidden input (or reads one line from stdin)
openyam-portal restart
openyam-portal jane-key status   # set or not set; the key itself is never printed
```

The key lives in `~/.config/openyam-portal/secrets.env` (mode 0600), which systemd loads into the service. It never
goes to the unit files, the logs or the terminal. `openyam-portal jane-key clear` removes it.

Jane's library is built on the Devbox from the champion's pinned Rust sources (`tools/portal_jane_bundle.py
build-ext`, see section 4); the portal checks that the build names those sources and their Cargo.lock before it loads
it. Where the champion's own pinned x86_64 build is present (it needs a CPU with the x86-64-v3 instructions), that
build is used instead.

If the Jane panel says she is not ready, its detail says why (for example, the assets did not verify, or an x86_64 CPU
lacks the x86-64-v3 instructions the champion's build needs). See [Troubleshooting](troubleshooting.md#jane).

## 11. Stops and recovery

| Stop | Kind | What it does | Recover |
|---|---|---|---|
| Red robot power switch, back of the Devbox (or a site emergency stop wired by your facility) | hardware | cuts power to every motor. The arms lose torque. Deactivate parks the arms before the torque goes off; the switch skips that, so expect the arms to sag or fall | support the arms, fix the cause, switch the robot back on. If the CAN card dropped off the bus, use Recover in the web app's CAN health (robot down) or reboot the Devbox with the CAN cables plugged in. Activate again (the homing run moves), then Reconnect backend and Arm in the portal |
| Anvil web app E-stop | software | freezes the arms where they are, torque on, whatever drives them; latches | Release (the robot is active again, holding where it froze, no driver attached), or Deactivate to turn the torque off in place (support the arms) |
| Portal Stop (Esc) | software | cancels a running Jane task, rejects commands still in flight, holds the measured position and freezes a moving gripper that holds nothing; latches | Reset (leaves the bench disarmed), then Arm |
| Lost controls lease (page closed, laptop asleep, tunnel dropped) | software | the portal stops motion, cancels Jane and disarms | reconnect, check the bench, Arm |
| Robot fault (Anvil phase `failed`) | Anvil | Anvil stops the robot on a fault | support the arms, Deactivate (torque off in place), then Activate |
| Portal restart or backend reconnect | software | a new connection: disarmed, nothing replayed | Arm again once the bench is live |

None of the software stops is safety-rated. The portal never homes, re-arms or resumes recording on its own.

Graceful shutdown:

1. Stop recording and wait until the dataset shows complete.
2. Disarm the portal.
3. Clear the workspace, then Deactivate in the Anvil web app (the arms return to rest, then the torque goes off).
4. Switch off the robot with the red switch, then the computer with the front switch (or leave the computer on).

## 12. Record and export

Record in the portal what the portal and Jane do. Record Quest demonstrations in the Anvil web app.

| | Portal recording | Anvil web app recording |
|---|---|---|
| Use it for | portal moves and Jane tasks | Quest teleop demonstrations |
| `action` | the targets the portal's controller commanded | the teleop commands |
| Start and stop | Recording panel: Task, Start recording, Stop recording | the web app, or right A and right B on the Quest |
| Output | `~/.local/share/openyam-portal/datasets/<id>/`: LeRobotDataset v3.0 (`lerobot/`), an Anvil Devbox MCAP session (`mcap/`), `index.parquet` and `manifest.json` | episodes and sessions on the Devbox, exported to LeRobot from the web app |

How the portal records (current defaults in `openyam_bench/portal/capture.py`):

- 15 fps in anvil mode. A frame is written only when the robot state and every camera have new data. Missing ticks
  are counted as gaps and never filled in; the frames on either side of a gap go to separate episodes.
- `observation.state` is the measured joints and gripper; `action` is what the portal commanded at the same instant.
- Every frame is journaled and flushed to disk. After Stop recording the dataset builds in the background (`saving`),
  is verified, then marked `complete`. After a crash or power loss the portal rebuilds the session from its journal on
  the next start (`recovering`). It never resumes recording on its own.
- A session stops at 30 minutes, and recording refuses to start or continue with less than 2 GiB free.

Export: in Datasets, press Export ZIP. The ZIP holds `<id>/manifest.json`, `<id>/index.parquet`, `<id>/lerobot/` and
`<id>/mcap/`. Archive hides a dataset from the list; Show archived lists it again, with Restore. Copy datasets off the Devbox
with the ZIP or `scp`.

## Where to go next

- [Troubleshooting](troubleshooting.md): symptoms, causes and fixes.
- [Acceptance evidence](acceptance.md): what the portal has passed on simulated arms.
- The printable quickstart card, with its source in
  [`tools/quickstart/`](https://github.com/couplet-physical-ai/openyam-bench/tree/main/tools/quickstart).
- [The real robot's interface](../anvil-interface.md) and [Switch to the real arms](real-arms.md): the legacy ROS 2
  path and our research notes.
- Installer reference:
  [`portal/ops/README.md`](https://github.com/couplet-physical-ai/openyam-bench/blob/main/portal/ops/README.md).
