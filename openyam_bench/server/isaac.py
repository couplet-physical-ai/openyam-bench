"""``isaac`` backend: the bench inside Isaac Sim 6.2 (Isaac Lab 3.0 venv) on a GPU box.

Loads ``scenes/bench/openyam_bench.usda`` (or any stage), finds both arm articulations at
``/World/Bench/{left,right}_arm``, drives them like Anvil's real stack does, renders the three
cameras on demand and exposes props + fluid counts. Uses the Isaac Sim 6.2 *experimental*
core (``isaacsim.core.experimental``) with physics stepped manually and rendering decoupled
(``/app/player/playSimulations = False``), so the server owns the clock (realtime, fast-forward
or single-step).

Arm actuation mirrors Anvil's MIT-mode joint impedance control: PhysX joint drives with
Anvil's teleop gains (kp ``[40, 65, 65, 25, 12, 12]``, kd ``[3, 4.5, 4.5, 0.7, 0.2, 0.2]``,
``gain_scale`` multiplies them) plus gravity compensation (Anvil: "gravity compensation via a
feed-forward torque"). ``gravity="ff"`` (default): real gravity on every link plus the PhysX gravity-compensation
torque of the current pose added every physics tick (static inverse dynamics of the arm's own
links; a held pitcher is NOT compensated, exactly like the real controller). Asset ``control``
variant ``anvil_teleop``. ``gravity="off"``: variant ``anvil_teleop_nograv``, gravity disabled on
the arm links (opt-in; not 1:1 with a payload). ``gravity="none"``: real gravity, no
compensation.

Gripper (Anvil's law, as asset and ``validate_isaac.py`` model it): one motor drives
``finger_joint1`` (``finger_joint2`` follows through the asset's mimic coupling) with Anvil's MIT
gains converted through the rack pinion (kp 0.1 N*m/rad -> 326.7 N/m, kd 0.04 -> 130.7 N*s/m)
toward the commanded position, plus the closing feed-forward ``gripper_feedforward_torque`` /
``m_per_rad`` (0.8 N*m -> 45.7 N) while the fingers are held open of a closing target by more
than ``gripper_error_threshold`` (3 mm), ramping down linearly inside it. NO LIMITS: joint
limits on the arm articulations are removed (+/-inf) and max efforts/velocities set to
unlimited (CONTRACT).

Robot: ``assets/openyam/usd/openyam_bimanual.usda`` (bench variant ``robot=openyam``).
``robot="standin"`` instead references the i2RT YAM (URDF converted once, cached) at the
placeholder bases. Frames: every pose the backend reports or accepts is in the bench frame
``world`` = Anvil's ``robot_mount`` (bimanual URDF root = bracket bottom face), not the USD
stage frame; the stage pose of that frame is ``description.stage_from_world``. Arm bases are
read from the stage (``link0``) and cameras are placed at the description's frames (derived
from URDF by :mod:`openyam_bench.specs`) when the stage disagrees.

Must run on the main thread of an Isaac Python (``source ~/isaaclab3/env.sh``); see ``yam serve``.
"""

from __future__ import annotations

import logging
import os
import re
import subprocess
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np

from ..control.gripper import finger_gains, gripper_feedforward
from ..description import ARM_SIDES, BenchDescription
from ..geometry import Pose
from ..types import CameraFrame, PropState
from .backend import ArmCommand, Backend, JointReading, PropSpec, Unsupported

log = logging.getLogger("openyam_bench.isaac")

__all__ = ["IsaacBackend"]

REPO = Path(__file__).resolve().parents[2]
DEFAULT_STAGE = REPO / "scenes" / "bench" / "openyam_bench.usda"
BIMANUAL_ASSET = REPO / "assets" / "openyam" / "usd" / "openyam_bimanual.usda"
CACHE = Path(os.environ.get("OPENYAM_CACHE", Path.home() / ".cache" / "openyam_bench"))
_UNLIMITED = 1.0e9
# placeholder-robot base positions in the bench stage (scenes/bench/openyam_bench.usda, robot=placeholder)
_STANDIN_BASES = {"left": (0.0, 0.19, 0.912), "right": (0.0, -0.19, 0.912)}
_WRIST_CAM_OFFSET = Pose.from_xyz_rpy(0.0, -0.06, 0.03)  # in the hand frame, looking along +z (optical)
_WRIST_NEAR_CLIP = 0.02  # m: wrist cameras' near plane, past the 12 mm lens barrel (specs camera_module.lens_length)


def _wxyz_to_xyzw(q) -> np.ndarray:
    q = np.asarray(q, dtype=float)
    return np.array([q[1], q[2], q[3], q[0]])


def _xyzw_to_wxyz(q) -> list[float]:
    return [float(q[3]), float(q[0]), float(q[1]), float(q[2])]


@dataclass
class _Arm:
    side: str
    root: str
    view: Any = None
    arm_idx: np.ndarray = field(default_factory=lambda: np.arange(6))
    grip_idx: list[int] = field(default_factory=list)  # driven finger DOFs (mimic followers excluded)
    grip_sign: list[float] = field(default_factory=list)
    grip_follow_idx: list[int] = field(default_factory=list)  # mimic followers (read only)
    grip_kp: float = 0.0  # N/m on each driven finger DOF
    grip_kd: float = 0.0  # N*s/m
    num_dofs: int = 0
    kp: np.ndarray = field(default_factory=lambda: np.zeros(6))
    kd: np.ndarray = field(default_factory=lambda: np.zeros(6))
    effort_mode: bool = False
    hand_path: str = ""


@dataclass
class _Cam:
    name: str
    path: str
    sensor: Any = None
    rtx: Any = None
    ready: bool = False


@dataclass
class _Prop:
    name: str
    path: str
    kind: str
    initial: list[float]
    view: Any = None
    size: list[float] = field(default_factory=list)
    mass: float = 0.0


# Removed props are parked, never deleted: deleting a prim that PhysX tensor views reference
# invalidates the whole simulation view (every articulation read then fails).
_PARK_Z = -50.0


class IsaacBackend(Backend):
    kind = "isaac"
    capabilities = frozenset({"velocity", "effort", "depth", "world", "fluid", "sim", "cameras"})

    def __init__(
        self,
        description: BenchDescription,
        *,
        stage: str | Path | None = None,
        headless: bool = True,
        physics_hz: float = 240.0,
        device: str = "cpu",
        gain_scale: float = 1.0,
        gravity: str = "ff",  # "ff" | "off" | "none"
        robot: str = "auto",  # "auto" | "openyam" | "standin"
        width: int | None = None,
        height: int | None = None,
    ):
        super().__init__(description)
        self.stage_path = Path(stage) if stage else DEFAULT_STAGE
        self.headless = headless
        self.device = device
        self.gain_scale = gain_scale
        if gravity not in ("ff", "off", "none"):
            raise ValueError("gravity must be ff | off | none")
        self.gravity = gravity
        self.robot = robot
        cam0 = next(iter(description.cameras.values()), None)
        self.width = width or (cam0.width if cam0 else 640)
        self.height = height or (cam0.height if cam0 else 480)
        description.control_hz = physics_hz
        self._t = 0.0
        self._arms: dict[str, _Arm] = {}
        self._cams: dict[str, _Cam] = {}
        self._props: dict[str, _Prop] = {}
        self._parked = 0
        self._parked_paths: set[str] = set()
        self._cmd: dict[str, ArmCommand] = {}
        self._fabric = False
        self._app = None
        self._use_openyam = False
        self.seed: int | None = None

    # ------------------------------------------------------------------ lifecycle
    def start(self) -> None:
        t0 = time.monotonic()
        argv, sys.argv = sys.argv, sys.argv[:1]  # SimulationApp forwards sys.argv to Kit
        from isaacsim import SimulationApp

        self._app = SimulationApp({"headless": self.headless, "width": 1280, "height": 720})
        sys.argv = argv
        import carb
        import isaacsim.core.experimental.utils.app as app_utils

        for ext in ("isaacsim.asset.importer.urdf", "isaacsim.sensors.experimental.rtx", "isaacsim.core.experimental.objects", "isaacsim.core.experimental.prims"):
            app_utils.enable_extension(ext)
        self._carb = carb
        self._app_utils = app_utils
        standin_usd = None
        use_openyam = self.robot == "openyam" or (self.robot == "auto" and BIMANUAL_ASSET.exists())
        self._use_openyam = use_openyam
        if not use_openyam:
            standin_usd = self._standin_usd()  # converts once; opens a temp stage, so before ours
        import isaacsim.core.experimental.utils.stage as stage_utils
        from pxr import Usd, UsdGeom, UsdPhysics

        self._Usd, self._UsdGeom, self._UsdPhysics = Usd, UsdGeom, UsdPhysics
        stage_utils.open_stage(str(self.stage_path))
        self.stage = stage_utils.get_current_stage()
        self._stage_utils = stage_utils
        self._select_robot(use_openyam, standin_usd)
        from isaacsim.core.simulation_manager import SimulationManager

        self._sm = SimulationManager
        SimulationManager.setup_simulation(dt=self.dt, device=self.device)
        self._prepare_arms()
        app_utils.play(commit=True)
        carb.settings.get_settings().set("/app/player/playSimulations", False)
        self._app.update()
        self._fabric = bool(SimulationManager.is_fabric_enabled())
        self._init_frame()
        self._init_arms()
        self._init_cameras()
        self._scan_props()
        log.info("isaac backend up in %.1f s: stage=%s robot=%s physics=%g Hz device=%s", time.monotonic() - t0, self.stage_path, "openyam" if use_openyam else "standin", 1 / self.dt, self.device)
        for path in getattr(self, "external_forces_every_iteration", {}):
            a = self.stage.GetPrimAtPath(path).GetAttribute("physxScene:enableExternalForcesEveryIteration")
            log.info("%s: physxScene:enableExternalForcesEveryIteration after play = %s", path, a.Get() if a else None)

    def close(self) -> None:
        if self._app is not None:
            try:
                self._app.close()
            except Exception:  # noqa: BLE001
                pass
            self._app = None

    # ------------------------------------------------------------------ setup helpers
    def _standin_usd(self) -> str:
        """i2RT YAM (the OpenYAM's lineage) as a stand-in articulation, URDF->USD cached."""
        out = CACHE / "standin" / "yam" / "yam.usda"
        if out.exists():
            return str(out)
        urdf = os.environ.get("OPENYAM_STANDIN_URDF")
        if not urdf:
            src = CACHE / "i2rt"
            if not src.exists():
                subprocess.run(["git", "clone", "--depth", "1", "https://github.com/i2rt-robotics/i2rt", str(src)], check=True, timeout=180,
                               env={**os.environ, "GIT_TERMINAL_PROMPT": "0"}, stdin=subprocess.DEVNULL)
            urdf = str(src / "i2rt" / "robot_models" / "arm" / "yam" / "v1" / "yam.urdf")
        from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig

        cfg = URDFImporterConfig(urdf_path=urdf, usd_path=str(CACHE / "standin"), fix_base=True, merge_fixed_joints=False,
                                 collision_from_visuals=False, allow_self_collision=False, joint_drive_type="force", joint_target_type="position")
        return str(URDFImporter().import_urdf(cfg))

    def _select_robot(self, use_openyam: bool, standin_usd: str | None) -> None:
        bench = self.stage.GetPrimAtPath("/World/Bench")
        vs = bench.GetVariantSets()
        if vs.HasVariantSet("robot"):
            vs.GetVariantSet("robot").SetVariantSelection("openyam" if use_openyam else "placeholder")
        if use_openyam:
            return
        Gf = __import__("pxr", fromlist=["Gf"]).Gf
        for side in ARM_SIDES:
            arm = self.stage.GetPrimAtPath(f"/World/Bench/{side}_arm")
            for child in arm.GetChildren():
                child.SetActive(False)  # static placeholder cylinders
            path = f"/World/Bench/{side}_arm/standin"
            self._stage_utils.add_reference_to_stage(standin_usd, path, variants=[("Physics", "physx")])
            xf = self._UsdGeom.Xformable(self.stage.GetPrimAtPath(path))
            xf.ClearXformOpOrder()
            xf.AddTranslateOp().Set(Gf.Vec3d(*_STANDIN_BASES[side]))

    def _prepare_arms(self) -> None:
        """Before play: no joint limits (CONTRACT); gravity off on the links if gravity="off"; TGS external forces at
        every iteration on the stage's PhysicsScene unless the stage authors it."""
        from pxr import PhysxSchema

        inf = float("inf")
        for side in ARM_SIDES:
            arm = self.stage.GetPrimAtPath(f"/World/Bench/{side}_arm")
            vs = arm.GetVariantSets()
            if vs.HasVariantSet("control"):  # yam-model asset: anvil_teleop | anvil_teleop_nograv | sim_hold
                vs.GetVariantSet("control").SetVariantSelection("anvil_teleop_nograv" if self.gravity == "off" else "anvil_teleop")
            for p in self._Usd.PrimRange(arm):
                for J in (self._UsdPhysics.RevoluteJoint, self._UsdPhysics.PrismaticJoint):
                    j = J(p)
                    if j:
                        j.CreateLowerLimitAttr().Set(-inf)
                        j.CreateUpperLimitAttr().Set(inf)
                if self.gravity == "off" and p.HasAPI(self._UsdPhysics.RigidBodyAPI):
                    PhysxSchema.PhysxRigidBodyAPI.Apply(p).CreateDisableGravityAttr().Set(True)
        self._external_forces_every_iteration()

    def _external_forces_every_iteration(self) -> None:
        """Before play: TGS applies external forces (our joint efforts: the gripper's closing feed-forward, the gravity
        feed-forward) at every position iteration, PhysX's and Isaac Lab's default (isaaclab_physx PhysxCfg
        enable_external_forces_every_iteration = True; turning it off is deprecated and "may cause noisy velocities"
        with TGS). The USD schema default is off, so a stage that does not author it ran without it: a firm grip then
        reads a phantom finger velocity of F*h/m with the fingers still, and on GPU PhysX a hold of one part by both
        hands can pump the finger pairs and throw the part (issue #1). A stage that authors the attribute keeps it."""
        from pxr import Sdf

        name = "physxScene:enableExternalForcesEveryIteration"
        self.external_forces_every_iteration = {}
        for p in self.stage.Traverse():
            if p.GetTypeName() != "PhysicsScene":
                continue
            a = p.GetAttribute(name)
            if a and a.HasAuthoredValue():
                v = bool(a.Get())
                self.external_forces_every_iteration[str(p.GetPath())] = f"{v} (authored by the stage)"
                if v:
                    log.info("%s: %s = True (authored by the stage)", p.GetPath(), name)
                else:
                    log.warning("%s: %s = False AUTHORED BY THE STAGE, kept: TGS applies the joint efforts once per step, "
                                "a firm grip reads a phantom finger velocity and on GPU a part held by both hands can be "
                                "thrown (openyam-bench issue #1)", p.GetPath(), name)
                continue
            p.CreateAttribute(name, Sdf.ValueTypeNames.Bool).Set(True)
            self.external_forces_every_iteration[str(p.GetPath())] = "True (set by the server: not authored by the stage)"
            log.info("%s: %s = True (not authored by the stage: set by the server, the PhysX default)", p.GetPath(), name)

    def _gravity_vector(self) -> np.ndarray:
        for p in self.stage.Traverse():
            if p.GetTypeName() == "PhysicsScene":
                sc = self._UsdPhysics.Scene(p)
                d = sc.GetGravityDirectionAttr().Get()
                m = sc.GetGravityMagnitudeAttr().Get()
                d = np.array(d if d is not None and np.linalg.norm(d) > 0 else (0, 0, -1), dtype=float)
                m = float(m) if m is not None and m > 0 else 9.81
                return d / np.linalg.norm(d) * m
        return np.array([0.0, 0.0, -9.81])

    def _init_frame(self) -> None:
        """Bench frame ``world`` = bracket origin (bimanual URDF root) in the stage."""
        br = self.stage.GetPrimAtPath("/World/Bench/bracket")
        T = self._world_matrix("/World/Bench/bracket") if br.IsValid() else np.eye(4)
        T[:3, :3] /= np.linalg.norm(T[:3, :3], axis=0)
        self._stage_T_world = T
        self._world_T_stage = np.linalg.inv(T)
        self.description.stage_from_world = Pose.from_matrix(T).to_list()

    def _to_world(self, T_stage: np.ndarray) -> Pose:
        T = T_stage.copy()
        T[:3, :3] /= np.linalg.norm(T[:3, :3], axis=0)  # strip scale
        return Pose.from_matrix(self._world_T_stage @ T)

    def _world_T_stage_parent(self, parent: str) -> np.ndarray:
        """inverse world matrix of ``parent`` (to express a stage pose in its local frame)."""
        return np.linalg.inv(self._world_matrix(parent))

    def _to_stage(self, pose: Pose) -> Pose:
        return Pose.from_matrix(self._stage_T_world @ pose.matrix)

    def _find(self, root: str, pred) -> list[str]:
        return [p.GetPath().pathString for p in self._Usd.PrimRange(self.stage.GetPrimAtPath(root)) if pred(p)]

    def _world_matrix(self, path: str) -> np.ndarray:
        prim = self.stage.GetPrimAtPath(path)
        m = self._UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(self._Usd.TimeCode.Default())
        return np.array(m).T  # USD is row-vector; transpose to column-vector convention

    def _init_arms(self) -> None:
        from isaacsim.core.experimental.prims import Articulation

        for side in ARM_SIDES:
            roots = self._find(f"/World/Bench/{side}_arm", lambda p: p.HasAPI(self._UsdPhysics.ArticulationRootAPI))
            if not roots:
                raise RuntimeError(f"no articulation under /World/Bench/{side}_arm (robot asset missing?)")
            a = _Arm(side, roots[0])
            a.view = Articulation(roots[0])
            names = list(a.view.dof_names)
            a.num_dofs = len(names)
            idx = {}
            followers = self._mimic_followers(f"/World/Bench/{side}_arm")
            for i, n in enumerate(names):
                m = re.search(r"(?:^|_)joint([1-8])$", n)
                if re.search(r"finger_joint\d$", n):
                    if n in followers:
                        a.grip_follow_idx.append(i)
                        continue  # finger_joint2 follows finger_joint1 (rack and pinion): drive the leader only
                    a.grip_idx.append(i)
                    a.grip_sign.append(1.0)
                elif m and int(m.group(1)) <= 6:
                    idx[int(m.group(1))] = i
                elif m:  # i2RT stand-in fingers joint7/joint8: open is negative travel (yam.urdf -0.047..0)
                    a.grip_idx.append(i)
                    a.grip_sign.append(-1.0)
            if sorted(idx) != [1, 2, 3, 4, 5, 6]:
                raise RuntimeError(f"{side} arm: cannot map DOFs {names} to joint1..joint6")
            a.arm_idx = np.array([idx[k] for k in range(1, 7)])
            d = self.description.arms[side]
            a.kp = np.asarray(d.kp[:6]) * self.gain_scale
            a.kd = np.asarray(d.kd[:6]) * self.gain_scale
            stiff = np.zeros((1, a.num_dofs), np.float32)
            damp = np.zeros((1, a.num_dofs), np.float32)
            stiff[0, a.arm_idx] = a.kp
            damp[0, a.arm_idx] = a.kd
            # gripper: Anvil MIT gains on the motor, seen through the rack pinion (N/m, N*s/m per DOF;
            # two driven DOFs without a mimic coupling share the motor)
            share = 1.0 / max(1, len(a.grip_idx))
            gkp, gkd = finger_gains(d.kp[6] * self.gain_scale, d.kd[6] * self.gain_scale, d.gripper.m_per_rad)
            a.grip_kp, a.grip_kd = gkp * share, gkd * share
            for gi in a.grip_idx:
                stiff[0, gi] = a.grip_kp
                damp[0, gi] = a.grip_kd
            a.view.set_dof_gains(stiffnesses=stiff, dampings=damp)
            a.view.set_dof_max_efforts(np.full((1, a.num_dofs), _UNLIMITED, np.float32))
            a.view.set_dof_max_velocities(np.full((1, a.num_dofs), _UNLIMITED, np.float32))
            def body(*names_):
                return self._find(f"/World/Bench/{side}_arm", lambda p: p.HasAPI(self._UsdPhysics.RigidBodyAPI)
                                  and any(p.GetName() == n or p.GetName().endswith("_" + n) for n in names_))

            hands = body("hand") or body("gripper", "link_6", "link6")
            a.hand_path = hands[0] if hands else ""
            # arm base (link0) in the bench frame -> description: SDK FK/IK use the asset's real mounting
            bases = body("link0", "base", "base_link")
            if bases:
                d.base_pose = self._to_world(self._world_matrix(bases[0])).to_list()
            self._arms[side] = a
            log.info("%s arm: root=%s dofs=%s grip=%s base=%s", side, a.root, names, a.grip_idx, d.base_pose[:3])

    def _mimic_followers(self, root: str) -> set[str]:
        """Joint names under ``root`` that follow another joint (mimic coupling; no drive of their own)."""
        out = set()
        for p in self._Usd.PrimRange(self.stage.GetPrimAtPath(root)):
            if not p.IsA(self._UsdPhysics.Joint):
                continue
            mode = p.GetCustomDataByKey("openyam:mimic")
            schemas = [str(x) for x in p.GetAppliedSchemas()]
            if mode == "independent":
                continue
            if mode or any("Mimic" in x for x in schemas):
                out.add(p.GetName())
        return out

    def _optical_in_stage(self, path: str) -> np.ndarray:
        T = self._world_matrix(path)
        T[:3, :3] = (T[:3, :3] / np.linalg.norm(T[:3, :3], axis=0)) @ np.diag([1.0, -1.0, -1.0])  # USD cam -> ROS optical
        return T

    def _expected_optical(self, cd) -> np.ndarray | None:
        """Stage pose of the camera's optical frame per the description (spec frames), if defined."""
        if not cd.mount_pose:
            return None
        local = Pose.from_list(cd.mount_pose).matrix
        if cd.mount in ("world", "bracket", ""):
            return self._stage_T_world @ local
        if cd.mount.startswith("follower_"):
            hand = self._arms["left" if "_l_" in cd.mount else "right"].hand_path
            if not hand:
                return None
            H = self._world_matrix(hand)
            H[:3, :3] /= np.linalg.norm(H[:3, :3], axis=0)
            return H @ local
        return None

    def _align_camera(self, name: str, path: str, cd) -> None:
        """Move the camera prim to the description's frame if the stage disagrees (> 2 mm or 0.5 deg).

        The description's frames come from URDF; a scene can lag behind the asset.
        """
        want = self._expected_optical(cd)
        if want is None:
            return
        have = self._optical_in_stage(path)
        dp = float(np.linalg.norm(have[:3, 3] - want[:3, 3]))
        cosang = (np.trace(have[:3, :3].T @ want[:3, :3]) - 1.0) / 2.0
        da = float(np.degrees(np.arccos(np.clip(cosang, -1.0, 1.0))))
        if dp < 0.002 and da < 0.5:
            return
        Gf = __import__("pxr", fromlist=["Gf"]).Gf
        prim = self.stage.GetPrimAtPath(path)
        usd_cam = want.copy()
        usd_cam[:3, :3] = want[:3, :3] @ np.diag([1.0, -1.0, -1.0])  # optical -> USD camera
        local = np.linalg.inv(self._world_matrix(prim.GetParent().GetPath().pathString)) @ usd_cam
        try:
            xf = self._UsdGeom.Xformable(prim)
            xf.ClearXformOpOrder()
            xf.AddTransformOp(opSuffix="openyam_spec").Set(Gf.Matrix4d(local.T.tolist()))
            log.warning("camera %s: stage pose was %.1f mm / %.1f deg off the spec frame; moved to it", name, dp * 1e3, da)
        except Exception:  # noqa: BLE001 - e.g. an instance proxy
            log.warning("camera %s: stage pose is %.1f mm / %.1f deg off the spec frame and cannot be moved", name, dp * 1e3, da, exc_info=True)

    def _clear_own_lens(self, name: str, path: str) -> None:
        """The SDK's wrist optical frame sits inside the asset's lens-barrel visual (M12, 12 mm),
        so with the asset's 1 cm near plane the camera renders its own barrel as a black disc
        12 mm away. A real sensor never sees its lens: push the near plane past it."""
        cam = self._UsdGeom.Camera(self.stage.GetPrimAtPath(path))
        attr = cam.GetClippingRangeAttr()
        near, far = attr.Get() or (0.01, 1000.0)
        if near < _WRIST_NEAR_CLIP:
            Gf = __import__("pxr", fromlist=["Gf"]).Gf
            attr.Set(Gf.Vec2f(_WRIST_NEAR_CLIP, far))
            log.info("camera %s: near clip %.3f -> %.3f m (past its own lens barrel)", name, near, _WRIST_NEAR_CLIP)

    def _init_cameras(self) -> None:
        for name, cd in self.description.cameras.items():
            path = cd.prim
            if not self.stage.GetPrimAtPath(path).IsValid() and cd.mount.startswith("follower_"):
                side = "left" if "_l_" in cd.mount else "right"
                found = self._find(f"/World/Bench/{side}_arm", lambda p: p.GetTypeName() == "Camera" and p.GetName() == "cam_wrist")
                path = found[0] if found else path
            if not self.stage.GetPrimAtPath(path).IsValid() and cd.mount.startswith("follower_"):
                side = "left" if "_l_" in cd.mount else "right"
                hand = self._arms[side].hand_path
                if hand:  # stand-in: put a wrist camera on the gripper link (optical +z = hand +z)
                    path = f"{hand}/cam_wrist"
                    self._make_camera(path, _WRIST_CAM_OFFSET)
            if not self.stage.GetPrimAtPath(path).IsValid():
                log.warning("camera %s: prim %s missing, camera disabled", name, path)
                continue
            if self._use_openyam:
                self._align_camera(name, path, cd)
            if cd.mount.startswith("follower_"):
                self._clear_own_lens(name, path)
            self._cams[name] = _Cam(name, path)
            # intrinsics from the USD camera -> description (K served to clients)
            cam = self._UsdGeom.Camera(self.stage.GetPrimAtPath(path))
            fl = cam.GetFocalLengthAttr().Get()
            hap = cam.GetHorizontalApertureAttr().Get()
            if fl and hap:
                cd.hfov_deg = float(np.degrees(2 * np.arctan(hap / (2 * fl))))
            cd.width, cd.height, cd.prim = self.width, self.height, path

    def _make_camera(self, path: str, local: Pose, K: np.ndarray | None = None, width: int | None = None, height: int | None = None) -> None:
        """USD camera at ``local`` (optical frame in the parent prim) with pinhole ``K``.

        USD pinhole: focal length ``fl`` and apertures in the same units; fx = fl * W / hap,
        fy = fl * H / vap; a positive aperture offset moves the film window right/up, so
        cx = W/2 - off_x * W / hap and cy = H/2 + off_y * H / vap.
        """
        Gf = __import__("pxr", fromlist=["Gf"]).Gf
        W, H = width or self.width, height or self.height
        if K is None:
            f = (W / 2) / np.tan(np.radians(82.0) / 2)
            K = np.array([[f, 0, W / 2], [0, f, H / 2], [0, 0, 1.0]])
        fl = 2.0
        hap, vap = fl * W / K[0, 0], fl * H / K[1, 1]
        cam = self._UsdGeom.Camera.Define(self.stage, path)
        cam.GetFocalLengthAttr().Set(fl)
        cam.GetHorizontalApertureAttr().Set(float(hap))
        cam.GetVerticalApertureAttr().Set(float(vap))
        cam.GetHorizontalApertureOffsetAttr().Set(float((W / 2 - K[0, 2]) * hap / W))
        cam.GetVerticalApertureOffsetAttr().Set(float((K[1, 2] - H / 2) * vap / H))
        cam.GetClippingRangeAttr().Set(Gf.Vec2f(0.01, 50.0))
        # optical (+z fwd, +y down) -> USD camera (-z fwd, +y up): flip y and z
        R = local.rotation @ np.diag([1.0, -1.0, -1.0])
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = R, local.position
        xf = self._UsdGeom.Xformable(cam.GetPrim())
        xf.ClearXformOpOrder()
        xf.AddTransformOp().Set(Gf.Matrix4d(T.T.tolist()))

    def _scan_props(self) -> None:
        for root in ("/World/Props", "/World/Pour"):
            prim = self.stage.GetPrimAtPath(root)
            if not prim.IsValid():
                continue
            for p in prim.GetChildren():
                if p.HasAPI(self._UsdPhysics.RigidBodyAPI):
                    pose = self._to_world(self._world_matrix(p.GetPath().pathString)).to_list()
                    self._props[p.GetName()] = _Prop(p.GetName(), p.GetPath().pathString, "usd", pose)

    # ------------------------------------------------------------------ time / joints
    def now(self) -> float:
        return self._t

    def read(self) -> dict[str, JointReading]:
        try:
            return self._read()
        except Exception:  # noqa: BLE001 - a stage edit may have invalidated the views: rebuild once
            log.exception("joint read failed; revalidating physics views")
            self._revalidate()
            return self._read()

    def _read(self) -> dict[str, JointReading]:
        out = {}
        for side, a in self._arms.items():
            q = a.view.get_dof_positions().numpy().reshape(-1)
            dq = a.view.get_dof_velocities().numpy().reshape(-1)
            tau = a.view.get_dof_projected_joint_forces().numpy().reshape(-1)
            if a.grip_idx:
                g = a.grip_idx[0]
                s = a.grip_sign[0]
                gq, gdq = s * q[g], s * dq[g]
                # effort like the real motor feedback: N*m on the gripper motor = joint forces on all
                # finger DOFs (the mimic pair shares the load) through the rack pinion
                f = sum(sg * tau[i] for i, sg in zip(a.grip_idx, a.grip_sign)) + sum(tau[i] for i in a.grip_follow_idx)
                gt = f * self.description.arms[side].gripper.m_per_rad
            else:
                gq = gdq = gt = 0.0
            out[side] = JointReading(q[a.arm_idx].astype(float), dq[a.arm_idx].astype(float), tau[a.arm_idx].astype(float), float(gq), float(gdq), float(gt))
        return out

    def write(self, commands: dict[str, ArmCommand]) -> None:
        self._cmd = commands

    def _apply(self) -> None:
        for side, a in self._arms.items():
            c = self._cmd.get(side)
            if c is None:
                continue
            n = a.num_dofs
            q = a.view.get_dof_positions().numpy().reshape(-1)
            effort = np.zeros(n, np.float32)
            if c.mode == "effort" and c.tau is not None:
                if not a.effort_mode:
                    stiff = np.zeros((1, n), np.float32)
                    damp = np.zeros((1, n), np.float32)
                    for gi in a.grip_idx:  # the gripper keeps its own law in effort mode
                        stiff[0, gi], damp[0, gi] = a.grip_kp, a.grip_kd
                    a.view.set_dof_gains(stiffnesses=stiff, dampings=damp)
                    a.effort_mode = True
                effort[a.arm_idx] = c.tau
                pt = q.astype(np.float32).copy()
                for gi, s in zip(a.grip_idx, a.grip_sign):
                    pt[gi] = s * c.gripper_q
                a.view.set_dof_position_targets(pt.reshape(1, n))
            else:
                if a.effort_mode:
                    self._restore_gains(a)
                pt = q.astype(np.float32).copy()
                vt = np.zeros(n, np.float32)
                pt[a.arm_idx] = c.q
                vt[a.arm_idx] = c.dq
                for gi, s in zip(a.grip_idx, a.grip_sign):
                    pt[gi] = s * c.gripper_q
                a.view.set_dof_position_targets(pt.reshape(1, n))
                a.view.set_dof_velocity_targets(vt.reshape(1, n))
            if self.gravity == "ff":
                # PhysX returns 6 root-wrench entries first even for a fixed base: keep the last D
                g = a.view.get_dof_gravity_compensation_forces()
                g = (g.numpy() if hasattr(g, "numpy") else np.asarray(g)).reshape(-1)[-n:]
                effort[a.arm_idx] += g[a.arm_idx].astype(np.float32)
            # gripper: Anvil closing feed-forward on top of the PD drive (finger coordinates)
            d = self.description.arms[side].gripper
            share = 1.0 / max(1, len(a.grip_idx))
            for gi, s in zip(a.grip_idx, a.grip_sign):
                effort[gi] = s * gripper_feedforward(s * float(q[gi]), c.gripper_q, c.gripper_torque, d.force_per_torque, d.error_threshold) * share
            a.view.set_dof_efforts(effort.reshape(1, n))

    def _restore_gains(self, a: _Arm) -> None:
        d = self.description.arms[a.side]
        stiff = np.zeros((1, a.num_dofs), np.float32)
        damp = np.zeros((1, a.num_dofs), np.float32)
        stiff[0, a.arm_idx] = a.kp
        damp[0, a.arm_idx] = a.kd
        for gi in a.grip_idx:
            stiff[0, gi] = a.grip_kp
            damp[0, gi] = a.grip_kd
        a.view.set_dof_gains(stiffnesses=stiff, dampings=damp)
        a.effort_mode = False

    def tick(self) -> None:
        self._apply()
        self._sm.step(steps=1, update_fabric=self._fabric)
        self._t += self.dt

    def set_joint_state(self, side: str, q: np.ndarray, gripper_q: float) -> None:
        a = self._arms[side]
        cur = a.view.get_dof_positions().numpy().reshape(1, -1).copy()
        cur[0, a.arm_idx] = q
        for gi, s in zip(a.grip_idx, a.grip_sign):
            cur[0, gi] = s * gripper_q
        a.view.set_dof_positions(cur)
        a.view.set_dof_velocities(np.zeros_like(cur))
        a.view.set_dof_position_targets(cur)

    # ------------------------------------------------------------------ cameras
    def render(self) -> None:
        self._app.update()

    def add_camera(self, cd) -> None:
        if cd.mount == "world":  # pose is in the bench frame: put the camera under a frame-aligned xform
            if not self.stage.GetPrimAtPath("/World/Bench/cams").IsValid():
                Gf = __import__("pxr", fromlist=["Gf"]).Gf
                xf = self._UsdGeom.Xformable(self._UsdGeom.Xform.Define(self.stage, "/World/Bench/cams").GetPrim())
                xf.ClearXformOpOrder()
                xf.AddTransformOp().Set(Gf.Matrix4d((self._world_T_stage_parent("/World/Bench") @ self._stage_T_world).T.tolist()))
            path = f"/World/Bench/cams/{cd.name}"
        else:
            hand = self._arms["left" if "_l_" in cd.mount else "right"].hand_path
            if not hand:
                raise Unsupported(f"no hand link found for {cd.mount}")
            path = f"{hand}/{cd.name}"
        self._make_camera(path, Pose.from_list(cd.mount_pose), cd.intrinsics, cd.width, cd.height)
        cd.prim = path
        self.description.cameras[cd.name] = cd
        self._cams[cd.name] = _Cam(cd.name, path)

    def remove_camera(self, name: str) -> None:
        cam = self._cams.pop(name)
        if cam.sensor is not None and hasattr(cam.sensor, "destroy"):
            cam.sensor.destroy()
        self.stage.RemovePrim(cam.path)
        self.description.cameras.pop(name, None)

    def _ensure_sensor(self, cam: _Cam) -> None:
        if cam.sensor is not None:
            return
        from isaacsim.sensors.experimental.rtx import CameraSensor, RtxCamera

        cd = self.description.cameras[cam.name]
        cam.rtx = RtxCamera(cam.path)
        cam.sensor = CameraSensor(cam.rtx, resolution=(cd.height, cd.width), annotators=["rgb", "distance_to_image_plane"])
        for _ in range(30):
            self._app.update()
            if cam.sensor.has_data():
                break
        cam.ready = True

    def read_camera(self, name: str, depth: bool = False) -> CameraFrame:
        cam = self._cams.get(name)
        if cam is None:
            raise KeyError(name)
        self._ensure_sensor(cam)
        rgb, _ = cam.sensor.get_data("rgb")
        rgb = np.asarray(rgb.numpy() if hasattr(rgb, "numpy") else rgb)[..., :3].astype(np.uint8)
        dep = None
        if depth:
            d, _ = cam.sensor.get_data("distance_to_image_plane")
            dep = np.asarray(d.numpy() if hasattr(d, "numpy") else d, dtype=np.float32).reshape(rgb.shape[:2])
        T = self._world_matrix(cam.path)
        T[:3, :3] = (T[:3, :3] / np.linalg.norm(T[:3, :3], axis=0)) @ np.diag([1.0, -1.0, -1.0])  # USD cam -> ROS optical
        pose = self._to_world(T)
        return CameraFrame(name=name, t=self._t, rgb=rgb, depth=dep, K=self.description.cameras[name].intrinsics, pose=pose)

    # ------------------------------------------------------------------ world
    def _prop_view(self, p: _Prop):
        """Rigid-body view of a prop. Static props (no RigidBodyAPI) raise ``LookupError``: the
        experimental ``RigidPrim`` wrapper would otherwise APPLY RigidBodyAPI and make them fall."""
        if p.view is None:
            from isaacsim.core.experimental.prims import RigidPrim

            bodies = self._find(p.path, lambda q: q.HasAPI(self._UsdPhysics.RigidBodyAPI))
            if not bodies:
                raise LookupError(f"prop {p.name!r} is static")
            p.view = RigidPrim(bodies[0])
        return p.view

    def _prop_state(self, p: _Prop) -> PropState:
        try:
            pos, quat = (x.numpy().reshape(-1) for x in self._prop_view(p).get_world_poses())
            pose = self._to_world(Pose(pos, _wxyz_to_xyzw(quat)).matrix)
            lv, av = (self._world_T_stage[:3, :3] @ x.numpy().reshape(-1) for x in self._prop_view(p).get_velocities())
        except Exception:  # noqa: BLE001 - static prims have no rigid view
            pose = self._to_world(self._world_matrix(p.path))
            lv = av = np.zeros(3)
        return PropState(p.name, p.kind, pose, np.asarray(lv, float), np.asarray(av, float), {"path": p.path, "size": p.size, "mass": p.mass})

    def world_list(self) -> list[PropState]:
        return [self._prop_state(p) for p in self._props.values()]

    def world_spawn(self, spec: PropSpec) -> PropState:
        from pxr import Gf, UsdPhysics

        if spec.name in self._props:
            raise ValueError(f"prop {spec.name!r} exists")
        path = f"/World/Props/{spec.name}"
        n = 1
        while path in self._parked_paths or self.stage.GetPrimAtPath(path).IsValid():
            path = f"/World/Props/{spec.name}_{n}"
            n += 1
        UsdGeom = self._UsdGeom
        if not self.stage.GetPrimAtPath("/World/Props").IsValid():
            UsdGeom.Xform.Define(self.stage, "/World/Props")
        if spec.kind == "usd":
            if not spec.usd:
                raise ValueError("kind 'usd' needs usd=<path>")
            self._stage_utils.add_reference_to_stage(spec.usd, path)
            prim = self.stage.GetPrimAtPath(path)
        else:
            xf = UsdGeom.Xform.Define(self.stage, path)
            prim = xf.GetPrim()
            geo_path = f"{path}/geom"
            sz = list(spec.size)
            if spec.kind == "box":
                g = UsdGeom.Cube.Define(self.stage, geo_path)
                g.GetSizeAttr().Set(1.0)
                UsdGeom.Xformable(g).AddScaleOp().Set(Gf.Vec3f(*(sz + [sz[-1]] * (3 - len(sz)))[:3]))
            elif spec.kind == "sphere":
                g = UsdGeom.Sphere.Define(self.stage, geo_path)
                g.GetRadiusAttr().Set(float(sz[0]))
            elif spec.kind == "cylinder":
                g = UsdGeom.Cylinder.Define(self.stage, geo_path)
                g.GetRadiusAttr().Set(float(sz[0]))
                g.GetHeightAttr().Set(float(sz[1] if len(sz) > 1 else 2 * sz[0]))
                g.GetAxisAttr().Set("Z")
            else:
                raise ValueError(f"unknown prop kind {spec.kind!r}")
            g.GetDisplayColorAttr().Set([Gf.Vec3f(*spec.color[:3])])
            UsdPhysics.CollisionAPI.Apply(g.GetPrim())
        pose = Pose.from_list(spec.pose)  # bench frame
        sp = self._to_stage(pose)
        xf = UsdGeom.Xformable(prim)
        xf.ClearXformOpOrder()
        xf.AddTranslateOp().Set(Gf.Vec3d(*sp.position))
        xf.AddOrientOp().Set(Gf.Quatf(*_xyzw_to_wxyz(sp.quat)))
        if spec.mass > 0:
            UsdPhysics.RigidBodyAPI.Apply(prim)
            UsdPhysics.MassAPI.Apply(prim).GetMassAttr().Set(float(spec.mass))
        mat_path = f"{path}/physics_material"
        mat = UsdPhysics.MaterialAPI.Apply(self._UsdShade().Material.Define(self.stage, mat_path).GetPrim())
        mat.CreateStaticFrictionAttr(float(spec.friction))
        mat.CreateDynamicFrictionAttr(float(spec.friction))
        self._bind_physics_material(prim, mat_path)
        self._props[spec.name] = _Prop(spec.name, path, spec.kind, pose.to_list(), size=list(spec.size), mass=spec.mass)
        self._app.update()  # let PhysX pick up the new body
        self._revalidate()
        return self._prop_state(self._props[spec.name])

    def _UsdShade(self):
        from pxr import UsdShade

        return UsdShade

    def _bind_physics_material(self, prim, mat_path: str) -> None:
        UsdShade = self._UsdShade()
        for p in self._Usd.PrimRange(prim):
            if p.HasAPI(self._UsdPhysics.CollisionAPI):
                UsdShade.MaterialBindingAPI.Apply(p).Bind(UsdShade.Material(self.stage.GetPrimAtPath(mat_path)), UsdShade.Tokens.weakerThanDescendants, "physics")

    def world_remove(self, name: str) -> None:
        """Remove ``name`` from the world. The prim is parked (hidden, no collisions, kinematic,
        far below the floor), not deleted, so live PhysX tensor views stay valid."""
        p = self._props.pop(name)
        prim = self.stage.GetPrimAtPath(p.path)
        if not prim.IsValid():
            return
        self._parked += 1
        far = Pose((0.0, 0.0, _PARK_Z - 2.0 * self._parked))
        try:
            self.world_set_pose_stage(p, far)
        except Exception:  # noqa: BLE001
            log.exception("parking %s", p.path)
        for q in self._Usd.PrimRange(prim):
            if q.HasAPI(self._UsdPhysics.CollisionAPI):
                self._UsdPhysics.CollisionAPI(q).CreateCollisionEnabledAttr().Set(False)
            if q.HasAPI(self._UsdPhysics.RigidBodyAPI):
                rb = self._UsdPhysics.RigidBodyAPI(q)
                rb.CreateVelocityAttr().Set((0.0, 0.0, 0.0))
                rb.CreateKinematicEnabledAttr().Set(True)
        self._UsdGeom.Imageable(prim).MakeInvisible()
        self._parked_paths.add(p.path)
        self._revalidate()

    def _revalidate(self) -> None:
        """Re-create the arm views if a stage edit invalidated PhysX tensor views."""
        from isaacsim.core.experimental.prims import Articulation

        for a in self._arms.values():
            ok = True
            try:
                ok = bool(a.view.is_physics_tensor_entity_valid())
            except Exception:  # noqa: BLE001
                ok = False
            if not ok:
                log.warning("%s arm view invalidated by a stage change; rebuilding", a.side)
                self._app.update()
                a.view = Articulation(a.root)
                self._restore_gains(a)
        for pr in self._props.values():
            if pr.view is not None:
                try:
                    if not pr.view.is_physics_tensor_entity_valid():
                        pr.view = None
                except Exception:  # noqa: BLE001
                    pr.view = None

    def world_set_pose(self, name: str, pose: Pose) -> None:
        self.world_set_pose_stage(self._props[name], self._to_stage(pose))

    def world_set_pose_stage(self, p: "_Prop", pose: Pose) -> None:
        try:
            v = self._prop_view(p)
            v.set_world_poses(positions=[pose.position.tolist()], orientations=[_xyzw_to_wxyz(pose.quat)])
            v.set_velocities(linear_velocities=[[0.0, 0.0, 0.0]], angular_velocities=[[0.0, 0.0, 0.0]])
        except Exception:  # noqa: BLE001 - static / non-rigid prop: move the USD xform
            from pxr import Gf

            xf = self._UsdGeom.Xformable(self.stage.GetPrimAtPath(p.path))
            xf.ClearXformOpOrder()
            xf.AddTranslateOp().Set(Gf.Vec3d(*pose.position))
            xf.AddOrientOp().Set(Gf.Quatf(*_xyzw_to_wxyz(pose.quat)))

    def world_reset(self) -> None:
        for p in self._props.values():
            self.world_set_pose(p.name, Pose.from_list(p.initial))

    def world_fluid(self, container: str) -> dict[str, Any]:
        """Particle count inside ``container`` via the hook
        (``sim.fluids.pour_setup.fluid_in_vessel``)."""
        if str(REPO) not in sys.path:
            sys.path.insert(0, str(REPO))
        try:
            from sim.fluids.pour_setup import fluid_in_vessel  # type: ignore
        except ImportError as e:
            raise Unsupported(f"no fluid hook in this checkout (sim/fluids/pour_setup.py): {e}") from e
        kw = {}
        if container in self._props:
            kw["vessel_path"] = self._props[container].path
        r = fluid_in_vessel(self.stage, vessel=container, **kw)
        total = r.get("total_ml") or 0.0
        return {"container": container, "inside": int(r.get("n", 0)), "ml": float(r.get("ml", 0.0)), "total_ml": float(total),
                "fraction": float(r.get("ml", 0.0)) / total if total else 0.0}

    # ------------------------------------------------------------------ sim
    def reset(self, seed: int | None = None) -> None:
        self.seed = seed
        self.world_reset()
