# Portal installer and operations

`portal/install.sh` installs the OpenYAM bench portal (`python -m openyam_bench.portal`) as an
unprivileged systemd service on the operator's Linux machine: the tower next to the bench, or a
laptop on the authorized robot VLAN. It never commands motion, never starts vendor processes,
never changes the host network and only scans the network when `--scan` is given.

## One-line installs

The latest GitHub Release (no GitHub account needed). Each release carries `install.sh` with its own archive URL
stamped in, `bench.tar.gz` and `bench.tar.gz.sha256`; the installer refuses an archive whose SHA-256 does not match:

```bash
curl -fsSL https://github.com/couplet-physical-ai/openyam-bench/releases/latest/download/install.sh | bash -s -- --host <robot-ip>
```

A copy of `install.sh` with no stamped URL (for example `portal/install.sh` from `main`) installs the latest release
too; `--release v0.1.0` pins one, `--github [--ref REF]` installs any commit through the GitHub CLI (`gh auth login`
first), and `--archive URL|FILE` installs a bundle you built yourself (below).

From a local checkout:

```bash
bash portal/install.sh --host <robot-ip>
```

Simulation instead of hardware: `--mode mock` or `--mode mujoco` (adds the `[twin]` extra). Try any of
them first with `--dry-run` (prints the plan and the unit files, changes nothing) or `--check`
(read-only preflight only).

## What goes where

| Path | Contents | On update |
|---|---|---|
| `~/.local/lib/openyam-portal/releases/<UTC time>-<revision>/` | source tree + `.venv` (editable install) + `RELEASE.json` | new dir per update; newest 3 kept |
| `.../releases/<release>/.openyam-install/` | the `portal.env` and unit files that release was installed with (0700/0600) | written with the release; `--rollback` to it restores them |
| `~/.local/lib/openyam-portal/current`, `previous` | symlinks to releases | swapped atomically |
| `~/.local/share/openyam-portal/` | `operator.key` (0600), `bench.json`, `datasets/`, runtime files | kept; `bench.json` only changes with `--host`/`--scan` (doctor `--fix`) |
| `~/.config/openyam-portal/portal.env` | installer settings (0600, `KEY=VALUE`, parsed, never sourced) | rewritten from flags + saved values; put back if the update fails |
| `~/.config/openyam-portal/secrets.env` | optional, yours: Jane's `JANE_LLM_*` settings and key (0600), loaded by systemd | never written by the installer |
| `~/.config/systemd/user/openyam-portal.service` | portal service, `Restart=always` | rewritten; put back if the update fails |
| `~/.config/systemd/user/openyam-portal-health.{service,timer}` | restart after 3 failed `/healthz` probes, every minute | rewritten; put back if the update fails |
| `~/.local/state/openyam-portal/install.log`, `doctor-last.json` | installer log (no secrets), last doctor result | appended / replaced |
| `~/.local/bin/openyam-portal` | link to `portal/ops/openyam-portal` in the current release | relinked |

`--system` puts the three units in `/etc/systemd/system` instead (still `User=` you, with `PrivateTmp`
and `ProtectSystem=full`); it needs passwordless sudo at install time and never prompts. An installed portal
keeps its scope and `--prefix`: to change either, run `openyam-portal uninstall` first, then install again
(the installer refuses, rather than leave the old unit running next to the new one).

## Update flow

1. Preflight (read-only): OS, not root, Python >= 3.10 with venv or uv, systemd reachable, linger,
   disk, listen address and port, robot IP (private literal only, one HTTP `GET /` through curl to anvil-web :8026, else legacy rosbridge :9090;
   never a scan), source access, and `secrets.env` (owner, mode; the key's value is never read out).
   The port counts as taken only while a socket LISTENs on it (`ss -Hltn 'sport = :PORT'`; without `ss`, a bind
   with `SO_REUSEADDR`): the TIME-WAIT leftovers of a portal that just stopped or was uninstalled do not block a
   reinstall, and a listener of the installed service itself (running, starting or stopping on that same port) is
   reported as the service, not as another program.
2. Fetch the source into a new release dir: copy of the checkout without `.git`, `.venv`, `renders/` and
   caches; or the archive after its SHA-256 matches `bench.tar.gz.sha256`; or the GitHub tarball of the
   resolved commit through `gh api`. Archive members are checked (no absolute paths, `..` or escaping links).
3. Fresh venv with `-e .[portal]` (`.[portal,twin]` for mujoco, `--extras` adds more); smoke test
   `python -m openyam_bench.portal --help`.
4. Anvil mode: read-only `python -m openyam_bench.doctor --config <root>/bench.json --json`, with
   `--host`/`--scan` and `--fix` only when passed on that run (the doctor then saves the target atomically;
   updates never re-apply an old `--host` over a target chosen later in the portal).
5. If a portal is running it must be idle (not armed, no task, not recording) unless `--force`. The installer asks
   the portal that runs now, on the port its installed unit uses (also when the update changes `--port`).
6. Write config and units, enable linger without prompting, swap `current`, restart, wait for
   `/healthz`.
7. Print the local operator link once, to the terminal only: `http://127.0.0.1:8787/#key=…`.

An update is a transaction. Before the doctor (step 4) the installer saves `portal.env`, the three units, the
`current`/`previous` links, whether the service was enabled and running, the health timer's state and
`bench.json`. If the new release does not answer `/healthz` within `--health-timeout`, or the run fails or is
interrupted after that point, it puts back whatever it had changed, runs `daemon-reload`, restarts the previous release
and checks `/healthz` on its original port (a portal that was stopped before the update stays stopped), restarts
the health timer if it ran, and removes the failed release (its log is in the journal:
`openyam-portal logs -n 200`). A failed `--port 8788` update therefore leaves the portal, the operator link and
the health timer on the old port, and the next plain `openyam-portal update` uses the last source that worked.
A refused update (portal busy) changes nothing, not even a `bench.json` its `--host` doctor run wrote. A first
install that never answers stays installed so its logs can be read.

`openyam-portal rollback` switches `current` to the previous release and restores the `portal.env` and units that
release was installed with (port, mode, source and every other setting), reloads systemd, restarts and checks
`/healthz` there. If the previous release does not answer, it goes back to the release and settings it came
from and exits non-zero. Releases installed by an older installer have no saved settings; the first update or
rollback with this installer records the settings they run with, and until then a rollback to one keeps the
current settings (with a warning). `openyam-portal update` runs the installer of the release that is current: on
an install made by an older installer, run the new `install.sh` once (the one-liner or a checkout) to get them.

## Day to day

```bash
openyam-portal status      # service, health, releases, linger, timer
openyam-portal logs -f     # journal
openyam-portal link        # print the operator link again
openyam-portal doctor      # read-only hardware check (add --host IP --fix to save a target)
openyam-portal update      # newest source with the saved settings
openyam-portal rollback    # previous release, with the settings it ran with
openyam-portal uninstall   # removes service and code, keeps recordings, key and config
```

`uninstall` leaves lingering enabled (other user services may rely on it); turn it off yourself with
`loginctl disable-linger $USER` if nothing else needs it. A reinstall right after `uninstall` reuses the kept
`portal.env` (source, port, mode) and operator key.

## Jane's language model

Jane's language-model layer is off until it is configured, and then calls only the endpoint you name. The settings
live in a file you own, `~/.config/openyam-portal/secrets.env` (mode 0600), which systemd loads into the service
(`EnvironmentFile=-…`, the `-` makes it optional). Without it Jane answers from her fast layer only.

| Variable | Meaning |
|---|---|
| `JANE_LLM_API` | `openai` (OpenAI-compatible Chat Completions: OpenAI, vLLM, Ollama, a LiteLLM proxy ...) or `anthropic` (Anthropic Messages API). Unset: off |
| `JANE_LLM_BASE_URL` | the API base, e.g. `https://api.openai.com/v1` or `http://127.0.0.1:11434/v1` (default: the provider's public endpoint) |
| `JANE_LLM_API_KEY` | the key (`openyam-portal jane-key set` writes it); not needed for a local server |
| `JANE_LLM_MODEL` | model id (default `claude-opus-5-5`, the model Jane runs on the floor) |
| `JANE_LLM_EFFORT` | `high` (default) or `xhigh` |

```bash
printf 'JANE_LLM_API=anthropic\nJANE_LLM_MODEL=claude-opus-5-5\n' >>~/.config/openyam-portal/secrets.env
openyam-portal jane-key set       # paste the key (hidden), or: printf '%s\n' "$KEY" | openyam-portal jane-key set
openyam-portal jane-key status    # set or not set; never prints the value
openyam-portal jane-key clear     # removes the key line, keeps the other lines
openyam-portal restart            # loads it; do this while the arms are idle
```

The key is never a command-line flag and never appears in the unit files, `portal.env`, `install.log`,
`RELEASE.json` or installer output. The installer refuses a `secrets.env` that is a symlink or owned by
someone else, and tightens a group/world-readable one to 0600. A `--preview` unit loads it too, and the
preflight warns there: a preview has no operator key, so anyone who reaches it can make Jane's model calls.
`--uninstall` keeps the file.

## Building the install bundle

```bash
portal/ops/build-archive.sh --slim --out ./installer-bundle --base-url https://downloads.example.com/openyam
```

writes `bench.tar.gz` (git archive of `HEAD`, reproducible), `bench.tar.gz.sha256` and `install.sh` with the
archive URL stamped in. Serve the three files from the same HTTPS directory, or copy them to a machine without
internet access and run `bash install.sh --archive bench.tar.gz`. `.github/workflows/release.yml` runs the same
command for every `v*` tag with `--base-url https://github.com/couplet-physical-ai/openyam-bench/releases/download/<tag>` and attaches the three files to the release. `--worktree` packs the working tree
instead of a commit, with exactly the same path rules (`portal/ops/archive_select.py`):

- Never shipped, in any mode: `.git`, environments, `renders/`, caches and byte code, and anything that looks
  like a credential or a log (`.env`, `*.env`, `*.key`, `*.pem`, ssh keys, `.netrc`, `.pgpass`, `*.log`,
  `logs/` ...). Dropped paths are listed by name. The build also fails if any file holds the model API key or
  archive token configured on the build machine (`JANE_LLM_API_KEY`, `OPENYAM_ARCHIVE_TOKEN`, or
  your `secrets.env`).
- `--slim` (recommended; about 46 MB instead of 84 MB) ships only what an installed portal runs from:

  | Path | Why |
  |---|---|
  | `LICENSE`, `NOTICE`, `LICENSES/`, `REUSE.toml` | licences and attributions |
  | `pyproject.toml`, `docs/quickstart.md` | the editable install (`readme` must exist) |
  | `openyam_bench/` | the portal, SDK, Jane runtime and the MuJoCo twin's scene, textures and render meshes |
  | `portal/install.sh`, `portal/ops/` | installer and operations CLI |
  | `specs/openyam.yaml`, `assets/openyam/urdf/openyam{,_bimanual}.urdf` | bench specs and frames (`openyam_bench.specs`) |
  | `assets/openyam/mjcf/`, `assets/openyam/meshes/` | the twin's arm, collision and bracket meshes |
  | `orb/anvil-openyam/meshes/openyam/LICENSE` | license and provenance of those meshes (MIT i2rt, CERN-OHL-S-2.0) |
  | `portal-assets/jane/`, `tools/portal_jane_bundle.py` | Jane's pinned assets, and the tool that rebuilds her extension on other CPUs |

  Docs, tests, scenes, OrbLang, Isaac and kit assets, research notes and acceptance tooling stay home.
- Jane: every file `portal-assets/jane/MANIFEST.json` pins must be in the archive with its pinned sha256, except
  the large files the manifest lists under `large_files` (her compiled library and the ResNet-18 weights), which
  are not in git: a matching copy in the worktree is included, otherwise they are left out with a note and the
  installed portal gets them with `tools/portal_jane_bundle.py fetch-weights` and `build-ext` (see
  `portal-assets/jane/README.md`). A changed or unpinned asset fails the build. `--no-jane` omits Jane.

`--python PATH` picks the interpreter for the build helpers (default: python3.12, 3.11, 3.10, 3.13, then python3 on `PATH`; CI images may have no `/usr/bin/python3`).
`--wheels --python-version 3.12` adds a wheelhouse so hosts without a package index can install with `--offline`.
