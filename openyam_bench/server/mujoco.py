"""``mujoco`` backend: the bench as real MuJoCo rigid-body physics on the CPU, with three live cameras.

Physics. Both arms are ``assets/openyam/mjcf/openyam.xml`` attached twice (joint origins, axes,
inertials, armature, damping, arm-joint friction loss, collision hulls, finger pads, the ``finger_joint2`` mimic
equality, the finger-finger contact exclusion), with the prefixes ``follower_l_`` / ``follower_r_`` at the
description's arm bases (Anvil SDK numbers via :mod:`openyam_bench.specs`), so MuJoCo's ``hand_tcp`` site equals the
SDK's FK. Two departures, both to match the Isaac twin: the actuator gains come from the description (Anvil's
gains; identical to the MJCF's for the arm), and the fingers carry no friction loss (the Isaac asset has none; the
MJCF's inferred 1 N per finger would hold Anvil's 0.1 N*m/rad gripper 6 mm off every target). Links of one arm can
collide with each other and with the other arm, the table, the bracket and the lift (real contact; Isaac turns
articulation self-collision off). The room is ``openyam_bench/models/mujoco/bench_scene.xml`` (floor, work table,
lift base, the bay's walls) plus the bracket and the pole camera housing added here. Frame = the SDK frame ``world``
(Anvil ``robot_mount``). One control period of the server (``description.control_hz``, 500 Hz) is one 2 ms MuJoCo
step. MuJoCo's friction loss is a soft constraint: inside the friction band J2/J3 creep into their targets over a
few seconds instead of sticking.

Actuation mirrors Anvil's MIT-mode joint impedance, like the Isaac backend: position actuators with the
description's kp/kd (Anvil teleop gains) toward the commanded joint target, plus ``kd * dq_target`` as velocity
feed-forward; gravity compensation of the arm's own links is the MJCF's ``gravcomp`` (a held payload is NOT
compensated, as on the real controller). ``effort`` mode zeroes the arm's PD and applies the commanded torques.

Gripper (Anvil's law, :mod:`openyam_bench.control.gripper`): one motor drives ``finger_joint1`` with the MIT gains
seen through the rack pinion (326.7 N/m, 130.7 N*s/m) plus the closing feed-forward (0.8 N*m -> 45.7 N, ramped
inside ``gripper_error_threshold``), recomputed on every physics step. ``finger_joint2`` has no drive of its own:
it follows through the model's mimic equality (the same leader-only drive the Isaac backend uses for its mimic
follower), and the reported gripper effort is the motor's torque (drive force on ``finger_joint1`` x
``m_per_rad``).

NO LIMITS (CONTRACT): no joint ranges, no force/velocity limits, no clamps, bounds, rate limits or latches.

Cameras. ``top``, ``wrist_l`` and ``wrist_r`` are rendered at the description's exact optical frames (the hand
link x ``mount_pose`` for the wrist cameras, ``mount_pose`` in ``world`` for the pole camera) and pinhole
intrinsics (``CameraDescription.intrinsics``), headless on the CPU: Mesa EGL (llvmpipe; ``LP_NUM_THREADS``
defaults to 2), else OSMesa, else a numpy wireframe fallback. Rendering runs on its own thread (MuJoCo releases the
GIL while it renders; the llvmpipe raster threads doing the pixel work run at nice +10 below the control loop), so
:meth:`read_camera` never blocks the control loop: it returns the newest frame, whose
``t`` is the simulation time of the state the image shows. When nothing moved since the last render, the image is
still exact and is re-issued with the current ``t`` instead of being drawn again (idle costs no rendering).
``CameraDescription.fps`` is set to the render rate (10 Hz target), so default subscriptions get fresh images, not
repeats. Measured on a shared 16-core Graviton (aarch64) host, two llvmpipe threads: one 640x480 view with shadows takes
40-50 ms, so a single watched camera holds 10 Hz and all three refresh at 6-7 Hz while something moves (a round
then idles a quarter of its own time, leaving CPU to the rest of the host); cameras nobody read for 3 s are not
drawn, and a still scene costs nothing. Physics meanwhile keeps realtime (simulated / wall time 1.000 in every run):
500 Hz ticks at p99 2.3 ms spacing on a quiet host; on this shared host at load 12 of 16 cores, other processes
push single ticks out by up to tens of ms, which the realtime clock catches up. About 1.5-1.7 cores for the whole
process. Visual meshes are reduced copies (``models/mujoco/meshes``, about 16k faces per arm
instead of 110k).
:meth:`freshness` reports per-camera frame time and age plus renderer stats (``extra["freshness"]`` in every
state, when the server supports it).

Props (``world`` API): box / sphere / cylinder bodies added to the model specification and recompiled in place
(the state of everything else is kept); ``mass`` 0 = static.
"""

from __future__ import annotations

import logging
import os
import re
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np

os.environ.setdefault("MUJOCO_GL", "egl")  # before mujoco is imported: never pull in GLFW/GLX on a headless host
import mujoco  # noqa: E402

from ..control.gripper import finger_gains, gripper_feedforward  # noqa: E402
from ..description import ARM_JOINTS, ARM_SIDES, BenchDescription, ros_prefix  # noqa: E402
from ..geometry import Pose  # noqa: E402
from ..types import CameraFrame, PropState  # noqa: E402
from .backend import ArmCommand, Backend, JointReading, PropSpec, Unsupported  # noqa: E402

log = logging.getLogger("openyam_bench.mujoco")

__all__ = ["MujocoBackend", "build_spec", "required_assets", "TWIN_DIR", "SCENE_XML"]

_PKG = Path(__file__).resolve().parents[1]
TWIN_DIR = _PKG / "models" / "mujoco"
SCENE_XML = TWIN_DIR / "bench_scene.xml"
RENDER_MESHES = TWIN_DIR / "meshes"
ARM_MJCF = Path("assets/openyam/mjcf/openyam.xml")
ARM_MESHES = Path("assets/openyam/meshes")
BRACKET_VISUAL = ("bracket", "bracket_metal")
BRACKET_COLLISION = ("bracket_c0", "bracket_c1", "bracket_c2", "bracket_c3")
_NEAR = 0.02  # m: camera near plane (past the wrist camera's own 12 mm lens barrel, as in the Isaac backend)
_FAR = 30.0
RENDER_NICE = 10  # nice increment of the llvmpipe raster threads over the main thread
_STILL_EPS = 1e-4  # rad / m since the last render: under 0.1 px in every camera, so that image is still exact
# visual only: specular / shininess so the black anodised arm reads in 3D under the bench lights. Albedos stay
# yam-model's, display-encoded (see _srgb).
_ARM_LOOK = {
    "arm_black": (0.42, 0.55),
    "gripper_body": (0.32, 0.45),
    "printed_black": (0.12, 0.2),
    "aluminium_bead_blasted": (0.45, 0.3),
    "camera_silver": (0.55, 0.55),
    "lens_black": (0.9, 0.9),
}
_PROP_KINDS = {"box": mujoco.mjtGeom.mjGEOM_BOX, "sphere": mujoco.mjtGeom.mjGEOM_SPHERE, "cylinder": mujoco.mjtGeom.mjGEOM_CYLINDER}


def _repo() -> Path:
    from .. import specs  # noqa: PLC0415

    return specs.repo_root() or _PKG.parent


def required_assets(repo: Path | None = None) -> list[Path]:
    """Every file the twin loads (for installers and preflight checks); all must exist."""
    repo = Path(repo) if repo else _repo()
    out = [SCENE_XML, TWIN_DIR / "textures" / "maple.png", TWIN_DIR / "textures" / "concrete.png", repo / ARM_MJCF]
    text = (repo / ARM_MJCF).read_text() if (repo / ARM_MJCF).exists() else ""
    for f in sorted(set(re.findall(r'file="([^"]+)"', text))):
        out.append(repo / ARM_MESHES / f)
    for n in BRACKET_VISUAL:
        out.append(repo / ARM_MESHES / "visual" / f"{n}.obj")
    for n in BRACKET_COLLISION:
        out.append(repo / ARM_MESHES / "collision" / f"{n}.obj")
    out += sorted(RENDER_MESHES.glob("*.obj"))
    return out


def _srgb(linear) -> list[float]:
    """Display-encode a linear albedo (sRGB transfer). material colors are linear (USD / Isaac, whose
    renders are sRGB-encoded); MuJoCo's classic renderer writes shaded values to the image as they are, so without
    this the arm's 0.035 black would render at 9/255 instead of the dark grey Isaac shows."""
    c = np.clip(np.asarray(linear, float), 0.0, 1.0)
    return list(np.where(c <= 0.0031308, 12.92 * c, 1.055 * c ** (1 / 2.4) - 0.055))


def _xyzw_to_wxyz(q) -> list[float]:
    return [float(q[3]), float(q[0]), float(q[1]), float(q[2])]


def _set_prm(obj, attr: str, idx: dict[int, float]) -> None:
    v = np.array(getattr(obj, attr), dtype=float)
    for i, x in idx.items():
        v[i] = x
    setattr(obj, attr, v)


def build_spec(description: BenchDescription, *, repo: Path | None = None, render_meshes: bool = True) -> "mujoco.MjSpec":
    """The bench as an ``MjSpec``: room + bracket + pole camera housing + both arms at the description's bases.

    ``render_meshes``: use the reduced visual meshes of ``models/mujoco/meshes`` (same shapes, about 15k faces per
    arm instead of 110k) where present; collision and inertia are always yam-model's.
    """
    repo = Path(repo) if repo else _repo()
    missing = [p for p in (SCENE_XML, repo / ARM_MJCF) if not p.exists()]
    if missing:
        raise FileNotFoundError(f"MuJoCo twin assets missing: {', '.join(map(str, missing))} (needs a repo checkout; OPENYAM_REPO)")
    spec = mujoco.MjSpec.from_file(str(SCENE_XML))
    mesh_root = (repo / ARM_MESHES).resolve()

    # bracket (bimanual URDF link `bracket` = world) and its collision hulls
    spec.add_material(name="bracket_black", rgba=[*_srgb([0.035, 0.035, 0.038]), 1], specular=0.35, shininess=0.45)
    spec.add_material(name="bracket_alu", rgba=[*_srgb([0.74, 0.745, 0.76]), 1], specular=0.5, shininess=0.4)
    br = spec.worldbody.add_body(name="bracket")
    for n, mat in zip(BRACKET_VISUAL, ("bracket_black", "bracket_alu"), strict=True):
        spec.add_mesh(name=f"bracket_{n}", file=str(mesh_root / "visual" / f"{n}.obj"))
        br.add_geom(name=f"bracket_{n}", type=mujoco.mjtGeom.mjGEOM_MESH, meshname=f"bracket_{n}", material=mat,
                    contype=0, conaffinity=0, group=2)
    for n in BRACKET_COLLISION:
        spec.add_mesh(name=f"bracket_{n}", file=str(mesh_root / "collision" / f"{n}.obj"))
        br.add_geom(name=f"bracket_{n}", type=mujoco.mjtGeom.mjGEOM_MESH, meshname=f"bracket_{n}", group=3)

    # pole camera housing (Anvil 60 FPS module) behind each world-mounted camera's optical frame
    for name, cd in description.cameras.items():
        if cd.mount in ("world", "bracket", "") and cd.mount_pose and cd.prim.endswith("cam_top"):
            p = Pose.from_list(cd.mount_pose)
            b = spec.worldbody.add_body(name=f"{name}_camera_module", pos=list(map(float, p.position)), quat=_xyzw_to_wxyz(p.quat))
            b.add_geom(name=f"{name}_camera_housing", type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.019, 0.019, 0.011],
                       pos=[0, 0, -0.016], material="camera_housing", contype=0, conaffinity=0, group=1)
            b.add_geom(name=f"{name}_camera_lens", type=mujoco.mjtGeom.mjGEOM_CYLINDER, size=[0.007, 0.004],
                       pos=[0, 0, -0.002], material="camera_housing", contype=0, conaffinity=0, group=1)

    for side in ARM_SIDES:
        a = description.arms[side]
        arm = mujoco.MjSpec.from_file(str(repo / ARM_MJCF))
        for m in arm.meshes:
            f = str(m.file)
            reduced = RENDER_MESHES / Path(f).name
            m.file = str(reduced) if (render_meshes and f.startswith("visual/") and reduced.exists()) else str(mesh_root / f)
        arm.meshdir = ""
        for el in list(arm.lights) + list(arm.keys):
            arm.delete(el)
        for mat in arm.materials:
            if mat.name in _ARM_LOOK:
                mat.specular, mat.shininess = _ARM_LOOK[mat.name]
                mat.rgba = [*_srgb(np.asarray(mat.rgba)[:3]), float(mat.rgba[3])]
        # Anvil MIT gains from the description (they match the MJCF; the description is the SDK's source of truth)
        for i, j in enumerate(ARM_JOINTS):
            act = arm.actuator(j)
            _set_prm(act, "gainprm", {0: a.kp[i]})
            _set_prm(act, "biasprm", {1: -a.kp[i], 2: -a.kd[i]})
        # Finger joints: the Isaac asset (the reference twin) has no finger joint friction; the MJCF's inferred 1 N per
        # finger would hold the leader 6 mm off any target under Anvil's 0.1 N*m/rad gain (2 N / 326.7 N/m), so the
        # gripper could not open from the ready pose's 44 mm to 50 mm. Match Isaac: no friction loss on the fingers.
        for jn in (a.gripper.joint, "finger_joint2"):
            arm.joint(jn).frictionloss = 0.0
        kpf, kdf = finger_gains(a.kp[6], a.kd[6], a.gripper.m_per_rad)
        act = arm.actuator(a.gripper.joint)
        _set_prm(act, "gainprm", {0: kpf})
        _set_prm(act, "biasprm", {1: -kpf, 2: -kdf})
        bp = Pose.from_list(a.base_pose)
        fr = spec.worldbody.add_frame(pos=list(map(float, bp.position)), quat=_xyzw_to_wxyz(bp.quat))
        fr.attach_body(arm.body(a.base_link), ros_prefix(side), "")
    return spec


@dataclass
class _ArmIdx:
    qadr: np.ndarray
    dadr: np.ndarray
    act: np.ndarray
    f1_q: int
    f1_d: int
    f2_q: int
    f2_d: int
    f_act: int
    hand: int
    kp: np.ndarray
    kd: np.ndarray
    effort: bool = False


@dataclass
class _Prop:
    name: str
    kind: str
    size: list[float]
    mass: float
    color: list[float]
    friction: float
    initial: list[float]
    static: bool


@dataclass
class _Snapshot:
    model: Any
    gen: int
    qpos: np.ndarray
    t: float
    world: int  # bumped by world edits that change the model in place (static prop poses)


@dataclass
class _CamState:
    frame: CameraFrame | None = None
    last_read: float = 0.0  # wall clock of the last read_camera
    want_depth: float = 0.0  # wall clock until which depth is rendered
    rendered_at: float = 0.0  # wall clock of the last real render
    render_ms: float = 0.0
    key: tuple | None = None  # (model generation, world version, camera parameters) of the last render
    q: np.ndarray | None = None  # qpos of the last render
    ready: threading.Event = field(default_factory=threading.Event)  # set once the first frame exists


class MujocoBackend(Backend):
    kind = "mujoco"
    capabilities = frozenset({"velocity", "effort", "depth", "world", "sim", "cameras"})
    #: cameras never block (own render thread): the server may read them off its control thread
    async_cameras = True

    def __init__(
        self,
        description: BenchDescription,
        *,
        render_hz: float = 10.0,
        render: bool = True,
        gl: str | None = None,
        shadows: bool = True,
        physics_hz: float | None = None,
        repo: Path | str | None = None,
    ):
        """``render_hz``: camera refresh rate (all cameras; rendering runs on its own thread). ``render=False``:
        physics only (cameras raise). ``gl``: ``egl`` | ``osmesa`` | ``wireframe`` (default: EGL, then OSMesa,
        then the wireframe fallback). ``physics_hz``: MuJoCo step rate (default = ``control_hz``; it must be a
        multiple of it)."""
        super().__init__(description)
        self.render_hz = float(render_hz)
        self.render_enabled = bool(render)
        self.gl_preference = gl
        self.shadows = bool(shadows)
        self._repo = Path(repo) if repo else None
        self._cmd: dict[str, ArmCommand] = {}
        self._props: dict[str, _Prop] = {}
        self._cams: dict[str, _CamState] = {}
        self._world_version = 0
        self._gen = 0
        self._instabilities = 0
        self._renderer: _RenderLoop | None = None
        for cd in description.cameras.values():
            cd.fps = self.render_hz
        self._spec = build_spec(description, repo=self._repo)
        ctrl_dt = 1.0 / description.control_hz
        hz = float(physics_hz) if physics_hz else 1.0 / self._spec.option.timestep
        self._substeps = max(1, int(round(hz * ctrl_dt)))
        self._spec.option.timestep = ctrl_dt / self._substeps  # on the spec, so a recompile (world edits) keeps it
        self.m = self._spec.compile()
        self.d = mujoco.MjData(self.m)
        self._index()
        for side in ARM_SIDES:
            a = description.arms[side]
            self._write_arm_state(side, np.asarray(a.home, float), float(a.home_gripper))
        mujoco.mj_forward(self.m, self.d)
        self._warn0 = int(self.d.warning[mujoco.mjtWarning.mjWARN_BADQACC].number)
        self._publish()

    # ------------------------------------------------------------------ model bookkeeping
    def _index(self) -> None:
        m = self.m
        old: dict[str, _ArmIdx] = getattr(self, "_idx", {})
        self._idx: dict[str, _ArmIdx] = {}
        for side in ARM_SIDES:
            a = self.description.arms[side]
            p = ros_prefix(side)
            jid = [m.joint(p + j).id for j in a.joint_names]
            f1, f2 = m.joint(p + a.gripper.joint).id, m.joint(p + "finger_joint2").id
            self._idx[side] = _ArmIdx(
                qadr=np.array([m.jnt_qposadr[j] for j in jid]), dadr=np.array([m.jnt_dofadr[j] for j in jid]),
                act=np.array([m.actuator(p + j).id for j in a.joint_names]),
                f1_q=int(m.jnt_qposadr[f1]), f1_d=int(m.jnt_dofadr[f1]), f2_q=int(m.jnt_qposadr[f2]), f2_d=int(m.jnt_dofadr[f2]),
                f_act=m.actuator(p + a.gripper.joint).id, hand=m.body(p + "hand").id,
                kp=np.asarray(a.kp[:6], float), kd=np.asarray(a.kd[:6], float),
                effort=old[side].effort if side in old else False,
            )
        for side, ai in self._idx.items():
            if ai.effort:
                self._arm_gains(side, zero=True)

    def _arm_gains(self, side: str, zero: bool) -> None:
        ai = self._idx[side]
        kp = np.zeros(6) if zero else ai.kp
        kd = np.zeros(6) if zero else ai.kd
        self.m.actuator_gainprm[ai.act, 0] = kp
        self.m.actuator_biasprm[ai.act, 1] = -kp
        self.m.actuator_biasprm[ai.act, 2] = -kd
        ai.effort = zero

    def _write_arm_state(self, side: str, q: np.ndarray, g: float) -> None:
        ai, d = self._idx[side], self.d
        d.qpos[ai.qadr] = q
        d.qvel[ai.dadr] = 0.0
        d.qpos[[ai.f1_q, ai.f2_q]] = g
        d.qvel[[ai.f1_d, ai.f2_d]] = 0.0
        d.ctrl[ai.act] = q
        d.ctrl[ai.f_act] = g
        d.qfrc_applied[ai.dadr] = 0.0
        d.qfrc_applied[ai.f1_d] = 0.0

    def _publish(self) -> None:
        """Hand the current state to the render thread (cheap: one small array copy)."""
        self._snap = _Snapshot(self.m, self._gen, self.d.qpos.copy(), float(self.d.time), self._world_version)

    def _recompile(self) -> None:
        """Rebuild the model in place (state kept). The render thread keeps drawing its snapshot of the old model
        until it picks up the next snapshot, then rebuilds its GL context for the new one."""
        self.m, self.d = self._spec.recompile(self.m, self.d)
        self._gen += 1
        self._index()
        mujoco.mj_forward(self.m, self.d)
        self._publish()

    # ------------------------------------------------------------------ lifecycle
    def start(self) -> None:
        if self.render_enabled and self._renderer is None:
            self._renderer = _RenderLoop(self, self.render_hz, self.gl_preference, self.shadows)
            self._renderer.start()
            if not self._renderer.first.wait(60.0):
                log.warning("mujoco: first camera frames not ready after 60 s; cameras will start late")
            log.info("mujoco twin: %d+%d dof, %d substep(s) of %.4f s, renderer %s", self.m.nq, self.m.nv, self._substeps,
                     self.m.opt.timestep, self._renderer.info)

    def close(self) -> None:
        r, self._renderer = self._renderer, None
        if r is not None:
            r.stop(5.0)

    def now(self) -> float:
        return float(self.d.time)

    # ------------------------------------------------------------------ joints
    def read(self) -> dict[str, JointReading]:
        d = self.d
        out = {}
        for side, ai in self._idx.items():
            # measured motor torque: the drive (PD or commanded effort, velocity feed-forward) + the gravity feed-forward
            tau = d.qfrc_actuator[ai.dadr] + d.qfrc_applied[ai.dadr] + d.qfrc_gravcomp[ai.dadr]
            g = self.description.arms[side].gripper
            gtau = (d.qfrc_actuator[ai.f1_d] + d.qfrc_applied[ai.f1_d]) * g.m_per_rad
            out[side] = JointReading(d.qpos[ai.qadr].copy(), d.qvel[ai.dadr].copy(), np.asarray(tau, float).copy(),
                                     float(d.qpos[ai.f1_q]), float(d.qvel[ai.f1_d]), float(gtau))
        return out

    def write(self, commands: dict[str, ArmCommand]) -> None:
        self._cmd = commands

    def _apply(self) -> None:
        d = self.d
        for side, c in self._cmd.items():
            ai = self._idx.get(side)
            if ai is None or c is None:
                continue
            if c.mode == "effort" and c.tau is not None:
                if not ai.effort:
                    self._arm_gains(side, zero=True)
                d.ctrl[ai.act] = d.qpos[ai.qadr]
                d.qfrc_applied[ai.dadr] = np.asarray(c.tau, float)
            else:
                if ai.effort:
                    self._arm_gains(side, zero=False)
                d.ctrl[ai.act] = c.q
                d.qfrc_applied[ai.dadr] = ai.kd * np.asarray(c.dq, float)  # MIT kd * dq_target (-kd*dq is the drive's)
            g = self.description.arms[side].gripper
            d.ctrl[ai.f_act] = c.gripper_q
            d.qfrc_applied[ai.f1_d] = gripper_feedforward(float(d.qpos[ai.f1_q]), float(c.gripper_q), float(c.gripper_torque),
                                                          g.force_per_torque, g.error_threshold)

    def tick(self) -> None:
        m, d = self.m, self.d
        for _ in range(self._substeps):
            self._apply()  # every physics step: the gripper feed-forward follows the finger within the period
            mujoco.mj_step(m, d)
        mujoco.mj_kinematics(m, d)  # mj_step leaves body poses one step behind qpos: keep frames == the state read
        n = int(d.warning[mujoco.mjtWarning.mjWARN_BADQACC].number)
        if n > self._warn0:
            self._instabilities += n - self._warn0
            log.error("mujoco: simulation became unstable at t=%.3f (MuJoCo reset the state); total %d", d.time, self._instabilities)
        self._warn0 = n
        self._publish()

    def set_joint_state(self, side: str, q: np.ndarray, gripper_q: float) -> None:
        self._write_arm_state(side, np.asarray(q, float).reshape(6), float(gripper_q))
        mujoco.mj_forward(self.m, self.d)
        self._publish()

    def reset(self, seed: int | None = None) -> None:
        """Props back to their spawn poses, every velocity and applied force zeroed (the server re-homes the arms).
        Deterministic: ``seed`` is accepted for the interface and changes nothing."""
        self.d.qvel[:] = 0.0
        self.d.qacc_warmstart[:] = 0.0
        self.d.qfrc_applied[:] = 0.0
        self.world_reset()

    # ------------------------------------------------------------------ cameras
    def add_camera(self, cd) -> None:
        if cd.mount not in ("world", "bracket", "") and mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_BODY, cd.mount) < 0:
            raise ValueError(f"camera mount {cd.mount!r}: not 'world' and not a body of the twin")
        cd.fps = self.render_hz
        self.description.cameras[cd.name] = cd
        if self._renderer is not None:
            self._renderer.kick()

    def remove_camera(self, name: str) -> None:
        self.description.cameras.pop(name, None)
        self._cams.pop(name, None)

    def read_camera(self, name: str, depth: bool = False) -> CameraFrame:
        if name not in self.description.cameras:
            raise KeyError(name)
        if self._renderer is None:
            raise Unsupported("mujoco backend: rendering is off (render=False) or the backend is not started")
        cs = self._cams.setdefault(name, _CamState())
        now = time.monotonic()
        if now - cs.last_read > 2.5:
            self._renderer.kick()  # this camera was idle (not rendered): refresh it now
        cs.last_read = now
        if depth:
            if cs.want_depth < now:
                self._renderer.kick()
            cs.want_depth = now + 5.0
        f = cs.frame
        if f is None:  # only right after start() or camera.add: wait (bounded) for the first image
            self._renderer.kick()
            cs.ready.wait(3.0)
            f = cs.frame
            if f is None:
                raise RuntimeError(f"camera {name!r}: no frame rendered yet")
        return f

    def render(self) -> None:
        """Rendering is continuous on the backend's own thread; nothing to do on the control thread."""

    def camera_pose(self, name: str, data=None, model=None) -> Pose:
        """Optical frame (+z forward, +x right, +y down) of camera ``name`` in ``world`` for the current state (or for
        ``data`` of ``model``: the render thread's snapshot)."""
        cd = self.description.cameras[name]
        d = data if data is not None else self.d
        local = Pose.from_list(cd.mount_pose) if cd.mount_pose else Pose()
        if cd.mount in ("world", "bracket", ""):
            return local
        b = mujoco.mj_name2id(model if model is not None else self.m, mujoco.mjtObj.mjOBJ_BODY, cd.mount)
        T = np.eye(4)
        T[:3, :3] = d.xmat[b].reshape(3, 3)
        T[:3, 3] = d.xpos[b]
        return Pose.from_matrix(T) @ local

    def freshness(self) -> dict:
        t = float(self.d.time)
        cams = {}
        for name, cs in list(self._cams.items()):
            f = cs.frame
            cams[name] = {"t": None if f is None else f.t, "age_s": None if f is None else max(0.0, t - f.t),
                          "render_ms": round(cs.render_ms, 2)}
        r = self._renderer
        out = {"t": t, "cameras": cams, "instabilities": self._instabilities}
        if r is not None:
            out["render"] = {"gl": r.info.get("gl"), "hz_target": self.render_hz, "hz": r.info.get("hz"), "error": r.info.get("error")}
        return out

    def status(self) -> dict:
        """Diagnostics: model size, physics rate, renderer (GL, device string, measured rates)."""
        r = self._renderer
        return {
            "model": {"nq": self.m.nq, "nv": self.m.nv, "nbody": self.m.nbody, "ngeom": self.m.ngeom, "timestep": self.m.opt.timestep,
                      "substeps": self._substeps, "generation": self._gen},
            "t": float(self.d.time), "instabilities": self._instabilities, "props": sorted(self._props),
            "render": dict(r.info) if r is not None else None,
        }

    # ------------------------------------------------------------------ world (props)
    def _prop_body(self, name: str) -> int:
        return self.m.body(f"prop_{name}").id

    def _prop_state(self, name: str) -> PropState:
        p = self._props[name]
        b = self._prop_body(name)
        pos, quat = self.d.xpos[b].copy(), self.d.xquat[b].copy()
        lin = ang = np.zeros(3)
        if not p.static:
            j = self.m.body_jntadr[b]
            v = self.d.qvel[self.m.jnt_dofadr[j]:self.m.jnt_dofadr[j] + 6]
            lin = v[:3].copy()
            ang = self.d.xmat[b].reshape(3, 3) @ v[3:6]  # free joint angular velocity is in the body frame
        pose = Pose(pos, np.array([quat[1], quat[2], quat[3], quat[0]]))
        return PropState(name, p.kind, pose, lin, ang, {"size": list(p.size), "mass": p.mass, "static": p.static})

    def world_list(self) -> list[PropState]:
        return [self._prop_state(n) for n in self._props]

    def world_spawn(self, spec: PropSpec) -> PropState:
        if spec.kind not in _PROP_KINDS:
            raise Unsupported(f"mujoco backend: prop kind {spec.kind!r} (have {sorted(_PROP_KINDS)})")
        if spec.name in self._props:
            raise ValueError(f"prop {spec.name!r} exists")
        sz = [float(v) for v in spec.size]
        if spec.kind == "box":
            size = [sz[0] / 2, sz[1] / 2, sz[2] / 2] if len(sz) >= 3 else [sz[0] / 2] * 3
        elif spec.kind == "sphere":
            size = [sz[0], 0, 0]
        else:
            size = [sz[0], (sz[1] if len(sz) > 1 else sz[0]) / 2, 0]
        pose = Pose.from_list(list(spec.pose))
        static = float(spec.mass) <= 0.0
        body = self._spec.worldbody.add_body(name=f"prop_{spec.name}", pos=list(map(float, pose.position)), quat=_xyzw_to_wxyz(pose.quat))
        if not static:
            body.add_freejoint(name=f"prop_{spec.name}")
        rgba = [*map(float, list(spec.color)[:3]), 1.0]
        kw: dict[str, Any] = {"name": f"prop_{spec.name}", "type": _PROP_KINDS[spec.kind], "size": size, "rgba": rgba,
                              "friction": [float(spec.friction), 0.005, 0.0001], "condim": 4 if not static else 3}
        if not static:
            kw["mass"] = float(spec.mass)
        body.add_geom(**kw)
        self._props[spec.name] = _Prop(spec.name, spec.kind, sz, float(spec.mass), list(spec.color), float(spec.friction),
                                       pose.to_list(), static)
        try:
            self._recompile()
        except Exception:
            self._spec.delete(body)
            self._props.pop(spec.name, None)
            raise
        return self._prop_state(spec.name)

    def world_remove(self, name: str) -> None:
        if name not in self._props:
            raise KeyError(name)
        self._spec.delete(self._spec.body(f"prop_{name}"))
        del self._props[name]
        self._recompile()

    def world_set_pose(self, name: str, pose: Pose) -> None:
        p = self._props[name]
        b = self._prop_body(name)
        pos, quat = list(map(float, pose.position)), _xyzw_to_wxyz(pose.quat)
        if p.static:
            self.m.body_pos[b] = pos
            self.m.body_quat[b] = quat
            sb = self._spec.body(f"prop_{name}")
            sb.pos, sb.quat = pos, quat
            self._world_version += 1
        else:
            j = self.m.body_jntadr[b]
            qa, da = self.m.jnt_qposadr[j], self.m.jnt_dofadr[j]
            self.d.qpos[qa:qa + 7] = pos + quat
            self.d.qvel[da:da + 6] = 0.0
        mujoco.mj_forward(self.m, self.d)
        self._publish()

    def world_reset(self) -> None:
        for name, p in self._props.items():
            self.world_set_pose(name, Pose.from_list(p.initial))


# ====================================================================== rendering
def _threads_named(prefix: str) -> list[int]:
    """Native ids of this process's threads whose name starts with ``prefix`` (Linux; [] elsewhere)."""
    out = []
    try:
        for d in Path("/proc/self/task").iterdir():
            try:
                if (d / "comm").read_text().startswith(prefix):
                    out.append(int(d.name))
            except (OSError, ValueError):
                continue
    except OSError:
        pass
    return out


def _lower_priority(tids: list[int]) -> None:
    """Raise the nice value of these threads to the main thread's + ``RENDER_NICE`` (never lowers it)."""
    try:
        target = min(19, os.getpriority(os.PRIO_PROCESS, os.getpid()) + RENDER_NICE)  # Linux: pid = main thread's tid
        for tid in tids:
            if os.getpriority(os.PRIO_PROCESS, tid) < target:
                os.setpriority(os.PRIO_PROCESS, tid, target)
    except (AttributeError, OSError):  # not Linux / not allowed: render at normal priority
        log.debug("mujoco: could not lower the render threads' priority", exc_info=True)


def _gl_context(width: int, height: int, preference: str | None):
    """(name, context) of the first headless GL that works: EGL (Mesa llvmpipe on a CPU host), then OSMesa."""
    os.environ.setdefault("LP_NUM_THREADS", "2")  # llvmpipe raster threads: keep the twin within two CPU threads
    order = [preference] if preference else []
    env = os.environ.get("MUJOCO_GL", "").lower()
    if env in ("egl", "osmesa") and env not in order:
        order.append(env)
    order += [g for g in ("egl", "osmesa") if g not in order]
    errors = []
    for name in order:
        try:
            if name == "egl":
                from mujoco.egl import GLContext  # noqa: PLC0415
            elif name == "osmesa":
                from mujoco.osmesa import GLContext  # noqa: PLC0415
            else:
                raise ValueError(f"unknown GL {name!r}")
            ctx = GLContext(width, height)
            ctx.make_current()
            return name, ctx
        except Exception as e:  # noqa: BLE001 - try the next one
            errors.append(f"{name}: {type(e).__name__}: {e}")
    raise RuntimeError("no headless OpenGL (" + "; ".join(errors) + ")")


class _RenderLoop(threading.Thread):
    """Owns the GL context; renders every camera of the description from the newest physics snapshot."""

    def __init__(self, be: MujocoBackend, hz: float, preference: str | None, shadows: bool):
        super().__init__(daemon=True, name="openyam-mujoco-render")
        self.be = be
        self.period = 1.0 / max(hz, 0.1)
        self.preference = preference
        self.shadows = shadows
        self._halt = threading.Event()
        self._kick = threading.Event()
        self.first = threading.Event()
        self.info: dict[str, Any] = {"gl": None, "device": None, "hz": None, "frames": 0, "reissued": 0, "error": None}
        self._ctx = None
        self._con = None
        self._gen = -1
        self._rounds: list[float] = []

    # -- control
    def kick(self) -> None:
        self._kick.set()

    def stop(self, timeout: float) -> None:
        self._halt.set()
        self._kick.set()
        self.join(timeout)

    # -- GL setup
    def _setup_gl(self) -> None:
        w, h = self._buffer_size()
        self.info["gl"], self._ctx = _gl_context(w, h, self.preference)
        try:
            from OpenGL import GL  # noqa: PLC0415

            self.info["device"] = GL.glGetString(GL.GL_RENDERER).decode(errors="replace")
        except Exception:  # noqa: BLE001
            self.info["device"] = "unknown"
        # Rendering yields to physics: Mesa's llvmpipe raster threads (pure C, they never hold the GIL; they do the
        # pixel work) run at a lower CPU priority than the control loop, so on a busy host the 500 Hz ticks keep their
        # slot. This thread stays at normal priority: it holds the GIL between MuJoCo calls, and a descheduled GIL
        # holder would stall the control loop.
        _lower_priority(_threads_named("llvmpipe"))

    def _buffer_size(self) -> tuple[int, int]:
        cams = list(self.be.description.cameras.values())
        return max([640] + [c.width for c in cams]), max([480] + [c.height for c in cams])

    def _build(self, model) -> None:
        if self._con is not None:
            self._con.free()
            self._con = None
        w, h = self._buffer_size()
        model.vis.global_.offwidth, model.vis.global_.offheight = w, h
        self._con = mujoco.MjrContext(model, mujoco.mjtFontScale.mjFONTSCALE_100)
        mujoco.mjr_setBuffer(mujoco.mjtFramebuffer.mjFB_OFFSCREEN, self._con)
        self._con.readDepthMap = mujoco.mjtDepthMap.mjDEPTH_ZEROFAR
        self._model = model
        self._scn = mujoco.MjvScene(model, maxgeom=4000)
        self._scn.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = self.shadows
        self._scn.flags[mujoco.mjtRndFlag.mjRND_SKYBOX] = 0  # the bay walls are the background (a skybox costs ~5 ms a view on llvmpipe)
        self._scn.flags[mujoco.mjtRndFlag.mjRND_FOG] = 1
        self._scn.flags[mujoco.mjtRndFlag.mjRND_REFLECTION] = 0
        self._opt = mujoco.MjvOption()
        self._opt.geomgroup[:] = 0
        self._opt.geomgroup[:3] = 1  # 0 props, 1 room, 2 robot visuals; 3 = collision hulls (hidden)
        self._opt.sitegroup[:] = 0
        self._pert = mujoco.MjvPerturb()
        self._vcam = mujoco.MjvCamera()
        mujoco.mjv_defaultFreeCamera(model, self._vcam)
        self._rdata = mujoco.MjData(model)
        self._size = (w, h)

    # -- loop
    def run(self) -> None:
        if self.preference == "wireframe":
            self.info["gl"] = "wireframe"
        else:
            try:
                self._setup_gl()
            except Exception as e:  # noqa: BLE001
                self.info["gl"] = "wireframe"
                self.info["error"] = f"no headless OpenGL: {type(e).__name__}: {e}"
                log.warning("mujoco: no headless OpenGL, cameras use the wireframe fallback (%s)", e)
        while not self._halt.is_set():
            t0 = time.monotonic()
            try:
                self._round()
            except Exception as e:  # noqa: BLE001
                self.info["error"] = f"{type(e).__name__}: {e}"
                log.exception("mujoco: render round failed")
                self._halt.wait(0.5)
            self.first.set()
            spent = time.monotonic() - t0
            self._kick.wait(max(self.period - spent, 0.25 * spent, 0.001))
            self._kick.clear()
        try:
            if self._con is not None:
                self._con.free()
            if self._ctx is not None:
                self._ctx.free()
        except Exception:  # noqa: BLE001 - process teardown: the context may already be gone
            log.debug("mujoco: freeing the GL context failed", exc_info=True)

    def _round(self) -> None:
        be = self.be
        snap: _Snapshot = be._snap
        now = time.monotonic()
        cams = [(n, cd) for n, cd in list(be.description.cameras.items())]
        states = {n: be._cams.setdefault(n, _CamState()) for n, _ in cams}
        # cameras nobody read for 3 s are skipped (a reader gets the last image with its true t, then fresh ones)
        active = [(n, cd) for n, cd in cams if states[n].frame is None or now - states[n].last_read < 3.0]
        if not active:
            return
        wire = self.info["gl"] == "wireframe"
        if not wire and (snap.gen != self._gen or self._size != self._buffer_size()):
            self._build(snap.model)
            self._gen = snap.gen
        todo = []
        for n, cd in active:
            cs = states[n]
            need_depth = cs.want_depth > now
            key = (snap.gen, snap.world, cd.width, cd.height, tuple(cd.mount_pose or ()), cd.mount, cd.hfov_deg, cd.fx, cd.fy, cd.cx, cd.cy)
            moved = (cs.frame is None or cs.key != key or cs.q is None or cs.q.shape != snap.qpos.shape
                     or float(np.max(np.abs(snap.qpos - cs.q))) > _STILL_EPS)
            if moved or (need_depth and cs.frame.depth is None):
                todo.append((n, cd, need_depth, key))
            elif cs.frame.t != snap.t:  # nothing moved since this image was drawn: it is exact for the current state
                f = cs.frame
                cs.frame = CameraFrame(f.name, snap.t, f.rgb, f.depth if need_depth else None, f.K, f.pose)
                self.info["reissued"] += 1
        if not todo:
            return
        t0 = time.monotonic()
        if wire:
            data = mujoco.MjData(snap.model)
            data.qpos[:] = snap.qpos
            mujoco.mj_kinematics(snap.model, data)
            for n, cd, _depth, key in todo:
                states[n].frame = self._wire(n, cd, data, snap)
                states[n].key, states[n].q = key, snap.qpos
                states[n].ready.set()
        else:
            d = self._rdata
            d.qpos[:] = snap.qpos
            d.time = snap.t
            mujoco.mj_kinematics(self._model, d)
            mujoco.mj_comPos(self._model, d)
            mujoco.mj_camlight(self._model, d)
            mujoco.mjv_updateScene(self._model, d, self._opt, self._pert, self._vcam, mujoco.mjtCatBit.mjCAT_ALL, self._scn)
            for n, cd, need_depth, key in todo:
                c0 = time.monotonic()
                states[n].frame = self._render(n, cd, d, snap.t, need_depth)
                states[n].render_ms = (time.monotonic() - c0) * 1e3
                states[n].rendered_at = c0
                states[n].key, states[n].q = key, snap.qpos
                states[n].ready.set()
        self.info["frames"] += len(todo)
        self._rounds.append(time.monotonic())
        self._rounds = [x for x in self._rounds if x > time.monotonic() - 5.0]
        if len(self._rounds) > 1:
            self.info["hz"] = round((len(self._rounds) - 1) / max(1e-6, self._rounds[-1] - self._rounds[0]), 2)
        self.info["round_ms"] = round((time.monotonic() - t0) * 1e3, 1)

    def _render(self, name: str, cd, d, t: float, need_depth: bool) -> CameraFrame:
        W, H = int(cd.width), int(cd.height)
        pose = self.be.camera_pose(name, d, self._model)
        K = cd.intrinsics
        fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
        R, p = pose.rotation, pose.position
        n, f = _NEAR, _FAR
        for i in range(2):
            gc = self._scn.camera[i]
            gc.pos[:] = p
            gc.forward[:] = R[:, 2]
            gc.up[:] = -R[:, 1]
            gc.frustum_near, gc.frustum_far = n, f
            gc.frustum_top = n * cy / fy
            gc.frustum_bottom = -n * (H - cy) / fy
            gc.frustum_center = n * (W / 2.0 - cx) / fx
            gc.frustum_width = n * W / (2.0 * fx)
            gc.orthographic = 0
        for i in range(self._scn.nlight):
            lt = self._scn.lights[i]
            if lt.headlight:
                lt.pos[:] = p
                lt.dir[:] = R[:, 2]
        vp = mujoco.MjrRect(0, 0, W, H)
        mujoco.mjr_render(vp, self._scn, self._con)
        rgb = np.empty((H, W, 3), np.uint8)
        dep = np.empty((H, W), np.float32) if need_depth else None
        mujoco.mjr_readPixels(rgb, dep, vp, self._con)
        rgb = np.ascontiguousarray(rgb[::-1])
        if dep is not None:
            raw = dep[::-1].astype(np.float64)  # reversed Z: 1 at the near plane, 0 at the far plane
            z = (f * n) / (raw * (f - n) + n)
            z[raw <= 0.0] = 0.0  # nothing hit (sky): 0 like the other backends
            dep = np.ascontiguousarray(z.astype(np.float32))
        return CameraFrame(name=name, t=t, rgb=rgb, depth=dep, K=K, pose=pose)

    def _wire(self, name: str, cd, data, snap) -> CameraFrame:
        """No OpenGL: a wireframe of both arms (body origins), the table outline and props, with the real pinhole."""
        from .mock import _seg  # noqa: PLC0415 - the mock backend's depth-tested line rasterizer

        be, m = self.be, snap.model
        K = cd.intrinsics
        pose = be.camera_pose(name, data, m)
        W2C = pose.inverse()
        img = np.full((cd.height, cd.width, 3), (24, 26, 30), np.uint8)
        x0, x1, y0, y1, z = 0.17, 0.92, -0.6, 0.6, -0.092
        for a, b in (((x0, y0, z), (x1, y0, z)), ((x1, y0, z), (x1, y1, z)), ((x1, y1, z), (x0, y1, z)), ((x0, y1, z), (x0, y0, z))):
            _seg(img, None, K, W2C, a, b, (150, 120, 80), thick=2)
        for side, color in (("left", (90, 170, 255)), ("right", (255, 170, 90))):
            p = ros_prefix(side)
            names = ["link0", "link1", "link2", "link3", "link4", "link5", "link6", "hand", "hand_tcp"]
            pts = [data.xpos[m.body(p + nm).id] for nm in names]
            for a, b in zip(pts[:-1], pts[1:], strict=True):
                _seg(img, None, K, W2C, a, b, color, thick=2)
            for fn in ("left_finger", "right_finger"):
                _seg(img, None, K, W2C, data.xpos[m.body(p + "hand").id], data.xpos[m.body(p + fn).id], (230, 230, 230), thick=2)
        for pn in be._props:
            c = data.xpos[m.body(f"prop_{pn}").id]
            for ax in np.eye(3) * 0.02:
                _seg(img, None, K, W2C, c - ax, c + ax, (220, 80, 80), thick=2)
        return CameraFrame(name=name, t=snap.t, rgb=img, depth=None, K=K, pose=pose)


# ====================================================================== smoke / QA plates
def _qa_poses(desc: BenchDescription) -> dict[str, dict[str, tuple[np.ndarray, float]]]:
    """Named bench states for QA plates: Anvil's ready pose, and both hands pointing down over the work table."""
    out = {"ready": {s: (np.asarray(desc.arms[s].home, float), float(desc.arms[s].home_gripper)) for s in ARM_SIDES}}
    reach = {}
    for s, (xyz, g) in {"left": ((0.40, 0.24, -0.032), 0.03), "right": ((0.46, -0.20, 0.008), 0.045)}.items():
        a = desc.arms[s]
        reach[s] = (a.chain().ik(a.base.inverse() @ Pose(xyz, [0, 1, 0, 0]), a.home).q, g)
    out["reach"] = reach
    return out


def main(argv: list[str] | None = None) -> int:
    """``python -m openyam_bench.server.mujoco --out DIR``: render every camera of the twin at named states to PNG."""
    import argparse  # noqa: PLC0415
    import json  # noqa: PLC0415

    from PIL import Image  # noqa: PLC0415

    from ..description import default_description  # noqa: PLC0415

    ap = argparse.ArgumentParser(prog="python -m openyam_bench.server.mujoco", description=main.__doc__)
    ap.add_argument("--out", required=True, help="directory for <prefix>_<state>_<camera>.png")
    ap.add_argument("--states", default="ready,reach", help="comma list of: ready, reach")
    ap.add_argument("--prefix", default="mujoco")
    args = ap.parse_args(argv)
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    be = MujocoBackend(default_description("mujoco"))
    be.start()
    poses = _qa_poses(be.description)
    names = list(be.description.cameras)
    report = {}
    try:
        for state in [s for s in args.states.split(",") if s]:
            for side, (q, g) in poses[state].items():
                be.set_joint_state(side, q, g)
            qpos = be.d.qpos.copy()
            for n in names:
                be.read_camera(n)
            be._renderer.kick()
            deadline = time.monotonic() + 30.0
            while time.monotonic() < deadline and not all(
                    be._cams[n].q is not None and np.array_equal(be._cams[n].q, qpos) for n in names):
                time.sleep(0.02)
            for n in names:
                f = be.read_camera(n)
                Image.fromarray(f.rgb).save(out / f"{args.prefix}_{state}_{n}.png")
            report[state] = {n: round(be._cams[n].render_ms, 1) for n in names}
        report["render"] = be.status()["render"]
        print(json.dumps(report, indent=1))
    finally:
        be.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
