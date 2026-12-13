"""Async SDK: :class:`AsyncBench` and friends. The sync :class:`~openyam_bench.Bench` wraps these.

Every pose argument accepts a :class:`Pose` or ``[x, y, z, qx, qy, qz, qw]``; poses are in
Anvil's ``world`` frame unless ``frame="base"`` (the arm's ``link0``).
"""

from __future__ import annotations

import asyncio
import contextlib
import time
from typing import Any, AsyncIterator, Sequence

import numpy as np

from ..control.kinematics import Chain
from ..control.trajectory import Trajectory
from ..description import BenchDescription, CameraDescription
from ..geometry import Pose
from ..types import ArmState, CameraFrame, GripperState, PropState, RobotState
from .transport import Transport

__all__ = ["AsyncBench", "AsyncArm", "AsyncGripper", "AsyncCamera", "AsyncCameras", "AsyncWorld", "AsyncSim", "Motion"]

PoseLike = Pose | Sequence[float]


def _pose(p: PoseLike) -> list[float]:
    return p.to_list() if isinstance(p, Pose) else list(map(float, p))


def _frame_from_wire(d: dict) -> CameraFrame:
    rgb = d["rgb"]
    if d.get("encoding", "raw") != "raw":
        import io

        from PIL import Image

        rgb = np.asarray(Image.open(io.BytesIO(rgb)).convert("RGB"))
    return CameraFrame(name=d["name"], t=float(d["t"]), rgb=np.asarray(rgb), depth=None if d.get("depth") is None else np.asarray(d["depth"]),
                       K=np.asarray(d["K"], dtype=float), pose=Pose.from_list(d["pose"]))


class Motion:
    """Handle to a motion started with ``wait=False``."""

    def __init__(self, bench: "AsyncBench", arm: str, info: dict):
        self._bench = bench
        self.arm = arm
        self.id: int = int(info["motion_id"])
        self.duration: float = float(info.get("duration", 0.0))
        self.info = info

    async def wait(self, timeout: float | None = None) -> dict:
        r = await self._bench._t.request("motion.wait", id=self.id, timeout=timeout)
        await self._bench._sync_cache()
        return r

    async def cancel(self) -> bool:
        return await self._bench._t.request("motion.cancel", id=self.id)

    def __repr__(self) -> str:
        return f"Motion(id={self.id}, arm={self.arm!r}, duration={self.duration:.2f}s)"


class AsyncGripper:
    """Anvil customizable gripper. ``position`` = ``finger_joint1`` (m per finger):
    ``-0.003`` closed with squeeze, ``0.05`` fully open; ``width`` = jaw opening = 2 x position."""

    def __init__(self, arm: "AsyncArm"):
        self._arm = arm

    @property
    def _g(self):
        return self._arm._bench.description.arms[self._arm.side].gripper

    async def state(self) -> GripperState:
        return (await self._arm.state()).gripper

    async def set(self, position: float, *, torque: float | None = None, wait: bool = True, timeout: float = 3.0) -> dict:
        """Position target in metres (Anvil ``finger_joint1``). ``torque`` N*m (Anvil
        ``gripper_feedforward_torque``: max closing torque, default 0.8, max 3)."""
        r = await self._arm._bench._t.request("gripper.command", arm=self._arm.side, position=float(position), torque=torque, wait=wait, timeout=timeout)
        if wait:
            await self._arm._bench._sync_cache()
        return r

    async def set_width(self, width: float, **kw) -> dict:
        """Jaw opening in metres (0 .. 0.10)."""
        return await self.set(float(width) / 2.0, **kw)

    async def open(self, **kw) -> dict:
        return await self.set(self._g.open, **kw)

    async def close(self, *, torque: float | None = None, **kw) -> dict:
        """Close with squeeze. Returns ``{"grasped": bool, "position": m}`` once the
        fingers stop (on the object or fully closed)."""
        return await self.set(self._g.closed, torque=torque, **kw)


class AsyncArm:
    """One OpenYAM arm (``bench.left`` / ``bench.right``)."""

    def __init__(self, bench: "AsyncBench", side: str):
        self._bench = bench
        self.side = side
        self.gripper = AsyncGripper(self)
        self._chain: Chain | None = None

    @property
    def description(self):
        return self._bench.description.arms[self.side]

    @property
    def chain(self) -> Chain:
        """Local kinematic model (FK/IK without a round trip)."""
        if self._chain is None:
            self._chain = self.description.chain()
        return self._chain

    @property
    def joint_names(self) -> list[str]:
        return list(self.description.joint_names)

    @property
    def base(self) -> Pose:
        """``world <- link0`` of this arm."""
        return self.description.base

    # -- state ----------------------------------------------------------------------
    async def state(self) -> ArmState:
        return (await self._bench.state()).arm(self.side)

    async def q(self) -> np.ndarray:
        return (await self.state()).q

    async def tcp(self, frame: str = "world") -> Pose:
        st = await self.state()
        return st.tcp if frame == "world" else st.tcp_base

    def fk(self, q: Sequence[float], frame: str = "world") -> Pose:
        p = self.chain.fk(q)
        return self.base @ p if frame == "world" else p

    def ik_local(self, pose: PoseLike, seed: Sequence[float] | None = None, frame: str = "world"):
        p = pose if isinstance(pose, Pose) else Pose.from_list(pose)
        if frame == "world":
            p = self.base.inverse() @ p
        return self.chain.ik(p, seed)

    async def ik(self, pose: PoseLike, *, frame: str = "world", seed: Sequence[float] | None = None) -> dict:
        return await self._bench._t.request("arm.ik", arm=self.side, pose=_pose(pose), frame=frame, seed=None if seed is None else list(seed))

    # -- planned motion ---------------------------------------------------------------
    async def _motion(self, op: str, wait: bool, **args) -> Motion | dict:
        res = await self._bench._t.request(op, arm=self.side, wait=wait, **args)
        if wait:
            await self._bench._sync_cache()
            return res
        return Motion(self._bench, self.side, res)

    async def move_joints(self, q: Sequence[float], *, duration: float | None = None, speed: float | None = None, accel: float | None = None, wait: bool = True) -> Motion | dict:
        """Smooth (min-jerk) joint move. ``duration`` (s) is used exactly when given;
        otherwise the fastest joint peaks at ``speed`` rad/s (default 1.0) / ``accel`` rad/s^2 (4.0)."""
        return await self._motion("arm.move_joints", wait, q=list(map(float, q)), duration=duration, speed=speed, accel=accel)

    async def move_to(self, pose: PoseLike, *, frame: str = "world", linear: bool = False, duration: float | None = None, speed: float | None = None, lin_speed: float | None = None, wait: bool = True) -> Motion | dict:
        """Move the TCP (``follower_x_hand_tcp``) to ``pose``.

        ``linear=False`` (default): IK once, then a min-jerk joint move (``speed`` rad/s).
        ``linear=True``: straight TCP line, peak ``lin_speed`` m/s (default 0.2)."""
        return await self._motion("arm.move_pose", wait, pose=_pose(pose), frame=frame, linear=linear, duration=duration, speed=speed, lin_speed=lin_speed)

    async def move_by(self, dx: float = 0.0, dy: float = 0.0, dz: float = 0.0, *, droll: float = 0.0, dpitch: float = 0.0, dyaw: float = 0.0, tool: bool = False, linear: bool = True, **kw) -> Motion | dict:
        """Relative TCP move, world axes (or ``tool=True`` for the TCP's own axes)."""
        cur = await self.tcp()
        target = cur.translated(dx, dy, dz, local=tool).rotated(droll, dpitch, dyaw, local=tool)
        return await self.move_to(target, linear=linear, **kw)

    async def follow(self, trajectory: Trajectory, *, wait: bool = True, approach: bool = False) -> Motion | dict:
        """Execute a time-parametrized joint trajectory exactly as given.
        ``approach=True`` prepends a min-jerk move from the current pose to its first point."""
        w = trajectory.to_wire()
        return await self._motion("arm.trajectory", wait, times=w["times"], positions=w["positions"], velocities=w["velocities"], approach=approach)

    async def stop(self) -> None:
        await self._bench._t.request("arm.stop", arm=self.side)

    # -- streaming --------------------------------------------------------------------
    async def servo(self, q: Sequence[float]) -> None:
        """Stream a joint target, applied exactly as sent (like Anvil's
        ``forward_position_controller``). Typical rate 30-500 Hz."""
        await self._bench._t.request("arm.servo_joints", arm=self.side, q=list(map(float, q)))

    async def servo_to(self, pose: PoseLike, *, frame: str = "world") -> np.ndarray:
        """Stream a TCP target (IK near the current config each call). Returns the joint solution."""
        r = await self._bench._t.request("arm.servo_pose", arm=self.side, pose=_pose(pose), frame=frame)
        return np.asarray(r["q"])

    async def set_velocity(self, dq: Sequence[float], *, timeout: float | None = None) -> None:
        await self._bench._t.request("arm.set_velocity", arm=self.side, dq=list(map(float, dq)), timeout=timeout)

    async def set_effort(self, tau: Sequence[float]) -> None:
        """Joint torques, N*m (simulation only)."""
        await self._bench._t.request("arm.set_effort", arm=self.side, tau=list(map(float, tau)))

    def __repr__(self) -> str:
        return f"<Arm {self.side} ({self.description.prefix}*)>"


class AsyncCamera:
    def __init__(self, bench: "AsyncBench", desc: CameraDescription):
        self._bench = bench
        self.description = desc
        self.name = desc.name

    @property
    def intrinsics(self) -> np.ndarray:
        return self.description.intrinsics

    async def read(self, *, depth: bool = False, encoding: str = "raw") -> CameraFrame:
        """One frame. ``encoding="jpeg"`` saves bandwidth over slow links (needs pillow)."""
        return _frame_from_wire(await self._bench._t.request("camera.read", name=self.name, depth=depth, encoding=encoding))

    async def stream(self, *, fps: float | None = None, depth: bool = False, encoding: str = "raw") -> AsyncIterator[CameraFrame]:
        """Latest-frame stream (slow consumers skip frames, never lag)."""
        async for d in self._bench._stream("camera", hz=fps or self.description.fps, name=self.name, depth=depth, encoding=encoding):
            yield _frame_from_wire(d)

    def __repr__(self) -> str:
        d = self.description
        return f"<Camera {d.name} {d.width}x{d.height}@{d.fps:g} {d.topic}>"


class AsyncCameras:
    """``bench.cameras.top``, ``bench.cameras["wrist_l"]``, ``for cam in bench.cameras``."""

    def __init__(self, bench: "AsyncBench"):
        self._bench = bench
        self._cams = {n: AsyncCamera(bench, d) for n, d in bench.description.cameras.items()}

    async def add(
        self,
        name: str,
        *,
        mount: str = "world",
        pose: PoseLike = (0, 0, 1, 0, 0, 0, 1),
        width: int = 640,
        height: int = 480,
        fx: float | None = None,
        fy: float | None = None,
        cx: float | None = None,
        cy: float | None = None,
        hfov_deg: float | None = None,
        fps: float = 30.0,
        depth: bool = True,
    ) -> AsyncCamera:
        """Add a camera at runtime (sim). ``mount``: ``"world"`` or ``"follower_l_hand"`` /
        ``"follower_r_hand"`` (moves with the hand). ``pose``: the optical frame (+z forward,
        +x right, +y down) in the mount frame. Intrinsics: ``fx, fy, cx, cy`` px (or ``hfov_deg``).
        Readable like the bench cameras and included in :meth:`AsyncBench.observe`."""
        d = await self._bench._t.request("camera.add", name=name, mount=mount, pose=_pose(pose), width=width, height=height,
                                         fx=fx, fy=fy, cx=cx, cy=cy, hfov_deg=hfov_deg, fps=fps, depth=depth)
        cd = CameraDescription.from_wire(d)
        self._bench.description.cameras[name] = cd
        cam = AsyncCamera(self._bench, cd)
        self._cams[name] = cam
        return cam

    async def remove(self, name: str) -> None:
        await self._bench._t.request("camera.remove", name=name)
        self._cams.pop(name, None)
        self._bench.description.cameras.pop(name, None)

    def __getattr__(self, name: str) -> AsyncCamera:
        try:
            return self.__dict__["_cams"][name]
        except KeyError:
            raise AttributeError(f"no camera {name!r}; have {sorted(self.__dict__['_cams'])}") from None

    def __getitem__(self, name: str) -> AsyncCamera:
        return self._cams[name]

    def __iter__(self):
        return iter(self._cams.values())

    def __len__(self) -> int:
        return len(self._cams)

    @property
    def names(self) -> list[str]:
        return list(self._cams)


class AsyncWorld:
    """Props in the simulated scene (sim backends only)."""

    def __init__(self, bench: "AsyncBench"):
        self._b = bench

    async def list(self) -> list[PropState]:
        return [PropState.from_wire(d) for d in await self._b._t.request("world.list")]

    async def get(self, name: str) -> PropState:
        for p in await self.list():
            if p.name == name:
                return p
        raise KeyError(name)

    async def spawn(self, name: str, kind: str = "box", *, size: Sequence[float] = (0.05, 0.05, 0.05), pose: PoseLike = (0.4, 0, 0.05, 0, 0, 0, 1), mass: float = 0.1, color: Sequence[float] = (0.8, 0.3, 0.2), usd: str | None = None, friction: float = 0.8) -> PropState:
        """Spawn a ``box`` (size x,y,z), ``sphere`` (r), ``cylinder`` (r, h) or ``usd`` prop."""
        return PropState.from_wire(await self._b._t.request("world.spawn", name=name, kind=kind, size=list(size), pose=_pose(pose), mass=mass, color=list(color), usd=usd, friction=friction))

    async def remove(self, name: str) -> None:
        await self._b._t.request("world.remove", name=name)

    async def set_pose(self, name: str, pose: PoseLike) -> None:
        """Teleport a prop (velocities zeroed)."""
        await self._b._t.request("world.set_pose", name=name, pose=_pose(pose))

    async def reset(self) -> None:
        await self._b._t.request("world.reset")

    async def fluid(self, container: str) -> dict:
        """Fluid inside a container (Isaac + the pour demo's fluid scene): ``{"container", "inside"
        (particles), "ml", "total_ml", "fraction"}``. Other backends raise ``unsupported``."""
        return await self._b._t.request("world.fluid", container=container)


class AsyncSim:
    """Simulation clock (sim backends only)."""

    def __init__(self, bench: "AsyncBench"):
        self._b = bench

    async def info(self) -> dict:
        return await self._b._t.request("sim.info")

    async def time(self) -> float:
        return float((await self.info())["t"])

    async def pause(self) -> dict:
        return await self._b._t.request("sim.mode", mode="paused")

    async def realtime(self, rate: float = 1.0) -> dict:
        return await self._b._t.request("sim.mode", mode="realtime", rate=rate)

    async def fast(self) -> dict:
        """Run as fast as the GPU allows (fast-forward)."""
        return await self._b._t.request("sim.mode", mode="fast")

    async def step(self, n: int = 1) -> dict:
        """Advance ``n`` control ticks (paused mode)."""
        return await self._b._t.request("sim.step", n=int(n))

    async def reset(self, seed: int | None = None, *, home: bool = True) -> dict:
        return await self._b._t.request("sim.reset", seed=seed, home=home)


class AsyncBench:
    """The whole bench: ``left``/``right`` arms, ``cameras``, ``world``, ``sim``.

    Use :func:`openyam_bench.connect_async` to make one.
    """

    def __init__(self, transport: Transport, hello: dict, cleanup=None):
        self._t = transport
        self.hello = hello
        self.description = BenchDescription.from_wire(hello["description"])
        self.left = AsyncArm(self, "left")
        self.right = AsyncArm(self, "right")
        self.arms = {"left": self.left, "right": self.right}
        self.cameras = AsyncCameras(self)
        self.world = AsyncWorld(self)
        self.sim = AsyncSim(self)
        self._cleanup = cleanup or []
        self._cache: RobotState | None = None
        self._cache_sub: int | None = None
        #: ``time.monotonic()`` when the background state stream last delivered a state
        self.state_received_at: float | None = None

    @property
    def backend(self) -> str:
        return self.description.backend

    @property
    def simulated(self) -> bool:
        return self.description.simulated

    # -- lifecycle -------------------------------------------------------------------
    async def close(self) -> None:
        await self._t.close()
        for fn in self._cleanup:
            try:
                fn()
            except Exception:  # noqa: BLE001
                pass

    async def __aenter__(self) -> "AsyncBench":
        return self

    async def __aexit__(self, *exc) -> None:
        await self.close()

    # -- state -----------------------------------------------------------------------
    async def state(self, *, fresh: bool = False) -> RobotState:
        """Latest state (from the background stream when enabled, else one request)."""
        if self._cache is not None and not fresh:
            return self._cache
        return RobotState.from_wire(await self._t.request("state.get"))

    async def keep_state(self, hz: float = 100.0) -> None:
        """Keep a local copy of the state fresh in the background (``state()`` then costs nothing)."""
        r = await self._t.request("subscribe", stream="state", hz=hz)
        self._cache_sub = r["sub"]

        def on(msg):
            st = RobotState.from_wire(msg["data"])
            if self._cache is None or st.seq > self._cache.seq:
                self._cache = st
                self.state_received_at = time.monotonic()

        self._t.on_event(self._cache_sub, on)
        st = RobotState.from_wire(await self._t.request("state.get"))
        if self._cache is None or st.seq > self._cache.seq:
            self._cache = st
            self.state_received_at = time.monotonic()

    def latest(self) -> tuple[RobotState | None, float | None]:
        """``(state, received_at)`` of the background stream without a round trip (thread-safe
        read; ``received_at`` is ``time.monotonic()``). ``(None, None)`` without :meth:`keep_state`."""
        return self._cache, self.state_received_at

    async def _stream(self, stream: str, **args) -> AsyncIterator[Any]:
        q: asyncio.Queue = asyncio.Queue(maxsize=1)
        r = await self._t.request("subscribe", stream=stream, **args)
        sub = r["sub"]

        def on(msg):
            if q.full():
                with contextlib.suppress(asyncio.QueueEmpty):
                    q.get_nowait()
            q.put_nowait(msg["data"])

        self._t.on_event(sub, on)
        try:
            while True:
                get = asyncio.ensure_future(q.get())
                closed = asyncio.ensure_future(self._t.closed.wait())
                done, _ = await asyncio.wait({get, closed}, return_when=asyncio.FIRST_COMPLETED)
                if get not in done:
                    get.cancel()
                    closed.cancel()
                    return
                closed.cancel()
                yield get.result()
        finally:
            self._t.off_event(sub)
            with contextlib.suppress(Exception):
                await self._t.request("unsubscribe", sub=sub)

    async def _sync_cache(self) -> None:
        """After a blocking command, make the cached state at least as new as its completion."""
        if self._cache_sub is not None:
            st = RobotState.from_wire(await self._t.request("state.get"))
            if self._cache is None or st.seq >= self._cache.seq:
                self._cache = st

    async def stream_state(self, hz: float = 100.0) -> AsyncIterator[RobotState]:
        async for d in self._stream("state", hz=hz):
            yield RobotState.from_wire(d)

    # -- robot-level -------------------------------------------------------------------
    async def home(self, *, speed: float | None = None, path: bool = False, wait: bool = True) -> dict:
        """Both arms to Anvil's ready pose ``[0, 0.55, 0.573, 0.2, 0, 0]``, gripper 0.044.
        ``path=True`` follows Anvil's homing waypoints (``home_positions`` rows)."""
        r = await self._t.request("robot.home", speed=speed, path=path, wait=wait)
        if wait:
            await self._sync_cache()
        return r

    async def dehome(self, *, speed: float | None = None, wait: bool = True) -> dict:
        """Anvil's dehoming: the homing path backwards, ending at all-zero joints."""
        r = await self._t.request("robot.home", speed=speed, reverse=True, wait=wait)
        if wait:
            await self._sync_cache()
        return r

    # -- LeRobot-style ---------------------------------------------------------------
    @property
    def state_names(self) -> list[str]:
        """``observation.state`` / ``action`` layout, Anvil converter order (14 entries)."""
        return self.description.state_names()

    async def observe(self, *, images: bool = True, depth: bool = False, encoding: str = "raw") -> dict[str, Any]:
        """One LeRobot-style observation: ``observation.state`` (14,) + ``observation.images.<cam>`` (H, W, 3)."""
        obs = await self._t.request("observation.get", images=images, depth=depth, encoding=encoding)
        if obs.get("encoding", "raw") != "raw":
            import io

            from PIL import Image

            for k in list(obs):
                if k.startswith("observation.images."):
                    obs[k] = np.asarray(Image.open(io.BytesIO(obs[k])).convert("RGB"))
        return obs

    async def act(self, action: Sequence[float] | dict[str, float] | np.ndarray) -> None:
        """Apply one action (absolute joint + gripper targets, Anvil layout; see :attr:`state_names`)."""
        if isinstance(action, dict):
            payload: Any = {k: float(v) for k, v in action.items()}
        else:
            payload = np.asarray(action, dtype=float).reshape(-1).tolist()
        await self._t.request("action.send", action=payload)

    # -- recording ---------------------------------------------------------------------
    async def start_recording(self, root: str, *, task: str = "", fps: float | None = None, repo_id: str = "local/openyam_bench",
                              cameras: list[str] | None = None, format: str = "lerobot", session: str = "session",
                              mcap_root: str | None = None) -> dict:
        """Start an episode, recorded ON THE SERVER (paths are server paths; sim-time exact).

        ``format``: ``"lerobot"`` = LeRobotDataset v3.0 at ``root`` exactly as Anvil's
        ``mcap-convert`` writes it (episodes append); ``"mcap"`` = a Devbox-layout MCAP session
        (``<mcap_root or root>/<session>/<NNNN>/``); ``"both"``. ``fps`` defaults to 30 (Anvil).
        """
        return await self._t.request("record.start", root=root, task=task, fps=fps, repo_id=repo_id, cameras=cameras,
                                     format=format, session=session, mcap_root=mcap_root)

    async def stop_recording(self, *, save: bool = True) -> dict:
        return await self._t.request("record.stop", save=save, timeout=600)

    @contextlib.asynccontextmanager
    async def recording(self, root: str, **kw):
        """``async with bench.recording("datasets/pour", task="pour water"): ...`` = one episode
        (keywords as :meth:`start_recording`)."""
        await self.start_recording(root, **kw)
        try:
            yield
        except BaseException:
            await self.stop_recording(save=False)
            raise
        else:
            await self.stop_recording(save=True)

    def __repr__(self) -> str:
        return f"<Bench {self.description.name} backend={self.backend} url={self._t.url}>"
