"""WebSocket front end of :class:`BenchServer` (protocol ``openyam-bench/1``)."""

from __future__ import annotations

import asyncio
import hmac
import io
import itertools
import logging
import threading
from pathlib import Path
from typing import Any

import numpy as np

from .. import protocol as P
from .._version import __version__
from ..control.kinematics import IKError
from ..control.trajectory import Trajectory, cartesian_line, min_jerk, retime
from ..description import ARM_SIDES
from ..geometry import Pose
from .backend import PropSpec, Unsupported
from .controller import MotionError

log = logging.getLogger("openyam_bench.net")

# Nominal planning defaults (timing only; nothing is ever clamped - CONTRACT: no limits)
_SPEED = 1.0  # rad/s peak joint speed of a planned joint move
_ACCEL = 4.0  # rad/s^2 peak joint acceleration of a planned joint move
_LIN_SPEED = 0.2  # m/s peak TCP speed of a linear move
_ANG_SPEED = 1.0  # rad/s peak TCP rotation speed of a linear move
_WEB_DIR = Path(__file__).resolve().parent.parent / "teleop" / "web"


class OpError(Exception):
    def __init__(self, code: str, message: str):
        super().__init__(message)
        self.code = code


def encode_image(img: np.ndarray, encoding: str, quality: int = 90) -> tuple[Any, str]:
    if encoding in ("raw", "", None):
        return img, "raw"
    try:
        from PIL import Image
    except ImportError:
        return img, "raw"
    buf = io.BytesIO()
    fmt = "JPEG" if encoding in ("jpeg", "jpg") else "PNG"
    Image.fromarray(img).save(buf, format=fmt, quality=quality)
    return buf.getvalue(), fmt.lower()


def frame_to_wire(frame, encoding: str = "raw", quality: int = 90) -> dict:
    data, enc = encode_image(frame.rgb, encoding, quality)
    return {
        "name": frame.name, "t": frame.t, "rgb": data, "encoding": enc,
        "depth": frame.depth, "K": frame.K, "pose": frame.pose.to_list(),
        "width": frame.width, "height": frame.height,
    }


class _Conn:
    _ids = itertools.count(1)

    def __init__(self, ws, loop: asyncio.AbstractEventLoop):
        self.ws = ws
        self.loop = loop
        self.id = next(self._ids)
        self.binary = True
        self.hello = False
        self.subs: dict[int, str] = {}
        self.pending: dict[int, dict] = {}  # latest-only event slot per subscription
        self.wake = asyncio.Event()
        self.lock = asyncio.Lock()

    async def send(self, msg: dict) -> None:
        data = P.encode(msg) if self.binary else P.encode_json(msg)
        async with self.lock:
            await self.ws.send(data)

    def post_event(self, sub: int, msg: dict) -> None:
        """Thread-safe: queue the newest event for ``sub`` (older unsent ones are dropped)."""

        def _put():
            self.pending[sub] = msg
            self.wake.set()

        self.loop.call_soon_threadsafe(_put)


class NetworkServer:
    def __init__(self, server, host: str, port: int):
        self.server = server
        self.host = host
        self.port = port
        self.loop: asyncio.AbstractEventLoop | None = None
        self._thread: threading.Thread | None = None
        self._ready = threading.Event()
        self._stop_evt: asyncio.Event | None = None
        self._error: BaseException | None = None
        self.bound_port: int | None = None
        self.conns: set[_Conn] = set()

    # ------------------------------------------------------------------ lifecycle
    def start(self) -> None:
        self._thread = threading.Thread(target=self._run, daemon=True, name="openyam-net")
        self._thread.start()
        if not self._ready.wait(15):
            raise RuntimeError("network server failed to start")
        if self._error is not None:  # e.g. the port is taken: fail now, not after the 15 s wait
            raise RuntimeError(f"network server failed to start on {self.host}:{self.port}: {self._error}") from self._error

    def stop(self) -> None:
        if self.loop and self._stop_evt:
            try:
                self.loop.call_soon_threadsafe(self._stop_evt.set)
            except RuntimeError:  # loop already closed
                pass

    def _run(self) -> None:
        self.loop = asyncio.new_event_loop()
        asyncio.set_event_loop(self.loop)
        try:
            self.loop.run_until_complete(self._main())
        except BaseException as e:  # noqa: BLE001
            self._error = e
            if self._ready.is_set():
                log.exception("network server stopped")
            self._ready.set()

    async def _main(self) -> None:
        from websockets.asyncio.server import serve

        self._stop_evt = asyncio.Event()
        self.server.events.append(self._fanout_event)
        async with serve(self._handle, self.host, self.port, max_size=64 * 2**20, process_request=self._http, compression=None) as srv:
            sock = next(iter(srv.sockets))
            self.bound_port = sock.getsockname()[1]
            self._ready.set()
            await self._stop_evt.wait()

    def _fanout_event(self, event: dict) -> None:
        for c in list(self.conns):
            if "events" in c.subs.values():
                sub = [k for k, v in c.subs.items() if v == "events"][0]
                c.loop.call_soon_threadsafe(asyncio.ensure_future, c.send({"ev": "event", "sub": sub, "data": event}))

    def _rejection(self, connection, request):
        """Handshake access check of a protected server (``BenchServer(token=...)`` and/or
        ``allowed_origins``). Browsers always send ``Origin`` on WebSocket handshakes and cannot
        add an ``Authorization`` header, so a protected socket is unreachable from web pages
        (no cross-site WebSocket hijacking of a robot socket on localhost)."""
        token = getattr(self.server, "token", None)
        origins = getattr(self.server, "allowed_origins", None)
        if token is None and origins is None:
            return None  # unprotected server (the SDK default): unchanged behavior
        origin = request.headers.get("Origin")
        if origin is not None and origin not in (origins or ()):
            return connection.respond(403, "forbidden origin\n")
        if token is not None:
            got = request.headers.get("Authorization", "")
            if not hmac.compare_digest(got.encode("utf-8", "replace"), f"Bearer {token}".encode()):
                return connection.respond(401, "unauthorized\n")
        return None

    def _http(self, connection, request):
        """Serve the teleop web page (and a health check) on the same port."""
        path = request.path.split("?")[0]
        protected = getattr(self.server, "token", None) is not None or getattr(self.server, "allowed_origins", None) is not None
        if path in ("/health", "/healthz") and request.headers.get("Upgrade", "").lower() != "websocket":
            return connection.respond(200, "ok\n")
        denied = self._rejection(connection, request)
        if denied is not None:
            return denied
        if request.headers.get("Upgrade", "").lower() == "websocket":
            return None
        if path in ("/", "/teleop", "/teleop/") and not protected:
            f = _WEB_DIR / "teleop.html"
            if f.exists():
                resp = connection.respond(200, f.read_text())
                resp.headers["Content-Type"] = "text/html; charset=utf-8"
                return resp
        return connection.respond(404, "openyam-bench: use a WebSocket client (see docs/api.md)\n")

    # ------------------------------------------------------------------ connection
    async def _handle(self, ws) -> None:
        conn = _Conn(ws, asyncio.get_running_loop())
        self.conns.add(conn)
        sender = asyncio.create_task(self._event_sender(conn))
        tasks: set[asyncio.Task] = set()
        try:
            async for raw in ws:
                try:
                    if isinstance(raw, (bytes, bytearray)):
                        conn.binary = True
                        msg = P.decode(raw)
                    else:
                        conn.binary = False
                        msg = P.decode_json(raw)
                except Exception as e:  # noqa: BLE001
                    await conn.send({"id": None, "ok": False, "error": {"code": "bad_request", "message": f"undecodable frame: {e}"}})
                    continue
                t = asyncio.create_task(self._dispatch(conn, msg))
                tasks.add(t)
                t.add_done_callback(tasks.discard)
        except Exception as e:  # noqa: BLE001
            log.debug("connection %d closed: %s", conn.id, e)
        finally:
            sender.cancel()
            for t in tasks:
                t.cancel()
            for sub in list(conn.subs):
                self.server.unsubscribe(sub)
            self.conns.discard(conn)

    async def _event_sender(self, conn: _Conn) -> None:
        while True:
            await conn.wake.wait()
            conn.wake.clear()
            batch, conn.pending = conn.pending, {}
            for msg in batch.values():
                try:
                    await conn.send(msg)
                except Exception:  # noqa: BLE001
                    return

    async def _dispatch(self, conn: _Conn, msg: dict) -> None:
        rid = msg.get("id")
        op = msg.get("op", "")
        args = msg.get("args") or {}
        try:
            if op != "hello" and not conn.hello:
                raise OpError("protocol", "send hello first")
            fn = getattr(self, "op_" + op.replace(".", "_"), None)
            if fn is not None and op in P.OPS:
                result = await fn(conn, **args)
            elif op in self.server.extra_ops:
                # ops registered by plugins (teleop, ROS bridges): async fn(net, conn, **args)
                result = await self.server.extra_ops[op](self, conn, **args)
            else:
                raise OpError("unknown_op", f"unknown op {op!r}")
            await conn.send({"id": rid, "ok": True, "result": result})
        except (OpError, MotionError) as e:
            await conn.send({"id": rid, "ok": False, "error": {"code": e.code, "message": str(e)}})
        except IKError as e:
            await conn.send({"id": rid, "ok": False, "error": {"code": "ik_failed", "message": str(e)}})
        except Unsupported as e:
            await conn.send({"id": rid, "ok": False, "error": {"code": "unsupported", "message": str(e)}})
        except KeyError as e:
            await conn.send({"id": rid, "ok": False, "error": {"code": "not_found", "message": f"not found: {e}"}})
        except (TypeError, ValueError) as e:
            await conn.send({"id": rid, "ok": False, "error": {"code": "bad_request", "message": str(e)}})
        except asyncio.TimeoutError:
            await conn.send({"id": rid, "ok": False, "error": {"code": "timeout", "message": f"{op} timed out"}})
        except asyncio.CancelledError:
            raise
        except Exception as e:  # noqa: BLE001
            log.exception("op %s failed", op)
            try:
                await conn.send({"id": rid, "ok": False, "error": {"code": "internal", "message": f"{type(e).__name__}: {e}"}})
            except Exception:  # noqa: BLE001
                pass

    # ------------------------------------------------------------------ helpers
    async def _call(self, fn, timeout: float | None = 30.0):
        fut = self.server.call(fn)
        return await asyncio.wait_for(asyncio.wrap_future(fut), timeout)

    def _arm(self, arm: str):
        if arm not in ARM_SIDES:
            raise OpError("bad_request", f"arm must be 'left' or 'right', got {arm!r}")
        return self.server.arms[arm]

    def _pose_in_world(self, arm: str, pose, frame: str) -> Pose:
        p = pose if isinstance(pose, Pose) else Pose.from_list(pose)
        if frame in ("world", None):
            return p
        if frame in ("base", "link0"):
            return self.server.arms[arm].base @ p
        raise OpError("bad_request", f"frame must be 'world' or 'base', got {frame!r}")

    async def _await_motion(self, fut, wait: bool, timeout: float | None):
        if not wait:
            return None
        return await asyncio.wait_for(asyncio.wrap_future(fut), timeout)

    # ------------------------------------------------------------------ ops: session
    async def op_hello(self, conn: _Conn, protocol: str = P.PROTOCOL, client: str = "", **_):
        major = protocol.rsplit("/", 1)[-1].split(".")[0]
        if not protocol.startswith("openyam-bench/") or int(major) != P.PROTOCOL_MAJOR:
            raise OpError("protocol", f"server speaks {P.PROTOCOL}, client asked for {protocol}")
        conn.hello = True
        return {"protocol": P.PROTOCOL, "server": __version__, "description": self.server.desc.to_wire(), "info": self.server.info()}

    async def op_state_get(self, conn, **_):
        return self.server.state.to_wire()

    async def op_subscribe(self, conn: _Conn, stream: str, hz: float = 0.0, name: str = "", depth: bool = False, encoding: str = "raw", quality: int = 90, **_):
        srv = self.server
        if stream == "state":
            hz = hz or srv.desc.state_hz
            holder: dict[str, int] = {}

            def cb(st):
                sid = holder.get("id")
                if sid is not None:
                    conn.post_event(sid, {"ev": "state", "sub": sid, "data": st.to_wire()})

            sub = await self._call(lambda: srv.subscribe_state(hz, cb))
            holder["id"] = sub
        elif stream == "camera":
            cam = srv.desc.cameras.get(name)
            if cam is None:
                raise OpError("not_found", f"no camera {name!r}; have {sorted(srv.desc.cameras)}")
            hz = hz or cam.fps
            holder = {}

            def cb(frame):
                sid = holder.get("id")
                if sid is not None:
                    conn.post_event(sid, {"ev": "camera", "sub": sid, "data": frame_to_wire(frame, encoding, quality)})

            sub = await self._call(lambda: srv.subscribe_camera(name, hz, depth and "depth" in srv.backend.capabilities, cb))
            holder["id"] = sub
        elif stream == "events":
            srv._sub_ids += 1
            sub = srv._sub_ids
        else:
            raise OpError("bad_request", "stream must be state | camera | events")
        conn.subs[sub] = stream
        return {"sub": sub, "hz": hz}

    async def op_unsubscribe(self, conn: _Conn, sub: int, **_):
        conn.subs.pop(sub, None)
        conn.pending.pop(sub, None)
        await self._call(lambda: self.server.unsubscribe(sub))
        return True

    # ------------------------------------------------------------------ ops: arms
    async def op_arm_servo_joints(self, conn, arm: str, q, **_):
        c = self._arm(arm)
        await self._call(lambda: c.servo_joints(np.asarray(q, dtype=float)))
        return True

    async def op_arm_servo_pose(self, conn, arm: str, pose, frame: str = "world", **_):
        c = self._arm(arm)
        p = self._pose_in_world(arm, pose, frame)
        q = await self._call(lambda: c.servo_pose(p))
        return {"q": q}

    async def op_arm_set_velocity(self, conn, arm: str, dq, timeout: float | None = None, **_):
        c = self._arm(arm)
        if "velocity" not in self.server.backend.capabilities and self.server.backend.kind != "anvil":
            raise OpError("unsupported", "velocity control not supported")
        await self._call(lambda: c.set_velocity(np.asarray(dq, dtype=float), self.server.backend.now(), timeout))
        return True

    async def op_arm_set_effort(self, conn, arm: str, tau, **_):
        if "effort" not in self.server.backend.capabilities:
            raise OpError("unsupported", f"effort control is not available on the {self.server.backend.kind} backend")
        c = self._arm(arm)
        await self._call(lambda: c.set_effort(np.asarray(tau, dtype=float)))
        return True

    def _q_now(self, c) -> np.ndarray:
        return c.last.q.copy() if c.last is not None else c.q_target.copy()

    def _plan_joint_move(self, c, q_goal: np.ndarray, duration: float | None, speed: float | None, accel: float | None) -> Trajectory:
        return min_jerk(self._q_now(c), np.asarray(q_goal, dtype=float), duration, peak_vel=speed or _SPEED, peak_acc=accel or _ACCEL, rate_hz=100.0)

    async def op_arm_move_joints(self, conn, arm: str, q, duration: float | None = None, speed: float | None = None, accel: float | None = None, wait: bool = True, timeout: float | None = None, **_):
        c = self._arm(arm)
        q_goal = np.asarray(q, dtype=float).reshape(6)

        def start():
            traj = self._plan_joint_move(c, q_goal, duration, speed, accel)
            m = c.start_trajectory(traj, self.server.backend.now())
            return m.id, traj.duration, m.future

        mid, dur, fut = await self._call(start)
        res = await self._await_motion(fut, wait, timeout or (dur * 3 + 10))
        return res or {"motion_id": mid, "duration": dur}

    async def op_arm_move_pose(self, conn, arm: str, pose, frame: str = "world", linear: bool = False, duration: float | None = None, speed: float | None = None, accel: float | None = None, lin_speed: float | None = None, wait: bool = True, timeout: float | None = None, **_):
        c = self._arm(arm)
        p_world = self._pose_in_world(arm, pose, frame)
        p_base = c.base.inverse() @ p_world

        def start():
            q_now = self._q_now(c)
            if linear:
                traj = cartesian_line(c.chain, q_now, p_base, duration=duration, lin_speed=lin_speed or _LIN_SPEED, ang_speed=_ANG_SPEED)
            else:
                r = c.chain.ik(p_base, q_now)
                if not r.success:
                    raise IKError(f"pose unreachable: residual {r.position_error * 1000:.1f} mm / {np.degrees(r.rotation_error):.1f} deg ({p_world})")
                traj = self._plan_joint_move(c, r.q, duration, speed, accel)
            m = c.start_trajectory(traj, self.server.backend.now())
            return m.id, traj.duration, m.future, traj.positions[-1]

        mid, dur, fut, q_goal = await self._call(start)
        res = await self._await_motion(fut, wait, timeout or (dur * 3 + 10))
        return res or {"motion_id": mid, "duration": dur, "q": q_goal}

    async def op_arm_trajectory(self, conn, arm: str, times, positions, velocities=None, wait: bool = True, timeout: float | None = None, approach: bool = False, **_):
        c = self._arm(arm)
        traj = Trajectory(np.asarray(times, dtype=float), np.asarray(positions, dtype=float), None if velocities is None else np.asarray(velocities, dtype=float))

        def start():
            t = traj
            q_now = c.last.q if c.last is not None else c.q_target
            if approach and np.max(np.abs(t.positions[0] - q_now)) > 1e-3:
                pre = self._plan_joint_move(c, t.positions[0], None, None, None)
                ts = np.concatenate([pre.times, pre.times[-1] + 1e-3 + (t.times - t.times[0])])
                t = Trajectory(ts, np.vstack([pre.positions, t.positions]), np.vstack([pre.velocities, t.velocities]))
            m = c.start_trajectory(t, self.server.backend.now())
            return m.id, t.duration, m.future

        mid, dur, fut = await self._call(start)
        res = await self._await_motion(fut, wait, timeout or (dur * 3 + 10))
        return res or {"motion_id": mid, "duration": dur}

    async def op_arm_stop(self, conn, arm: str, **_):
        c = self._arm(arm)
        await self._call(c.stop)
        return True

    async def op_arm_ik(self, conn, arm: str, pose, frame: str = "world", seed=None, **_):
        c = self._arm(arm)
        p_base = c.base.inverse() @ self._pose_in_world(arm, pose, frame)
        s = np.asarray(seed, dtype=float) if seed is not None else (c.last.q if c.last is not None else None)
        r = c.chain.ik(p_base, s)
        return {"q": r.q, "success": r.success, "position_error": r.position_error, "rotation_error": r.rotation_error}

    async def op_gripper_command(self, conn, arm: str, position: float | None = None, width: float | None = None, torque: float | None = None, wait: bool = False, timeout: float = 3.0, **_):
        c = self._arm(arm)
        if position is None and width is None:
            raise OpError("bad_request", "give position (m, finger_joint1) or width (m, jaw opening)")
        pos = float(position) if position is not None else float(width) / 2.0
        await self._call(lambda: c.set_gripper(pos, torque))
        if not wait:
            return {"target": c.gripper_target}
        loop = asyncio.get_running_loop()
        deadline = loop.time() + timeout
        await asyncio.sleep(0.05)
        still_since = None
        while loop.time() < deadline:
            g = self.server.state.arm(arm).gripper
            if abs(g.position - g.target) < c.desc.gripper.error_threshold:
                return {"target": g.target, "position": g.position, "grasped": g.grasped}
            # stopped short of the target (on an object or a mechanical stop) for 0.2 s
            still_since = (still_since or loop.time()) if abs(g.velocity) < 0.002 else None
            if still_since is not None and loop.time() - still_since > 0.2:
                return {"target": g.target, "position": g.position, "grasped": g.grasped}
            await asyncio.sleep(0.01)
        g = self.server.state.arm(arm).gripper
        return {"target": g.target, "position": g.position, "grasped": g.grasped, "timeout": True}

    async def op_motion_wait(self, conn, id: int, timeout: float | None = None, **_):
        for c in self.server.arms.values():
            m = c.motion
            if m is not None and m.id == id:
                return await asyncio.wait_for(asyncio.wrap_future(m.future), timeout)
        return {"motion_id": id, "done": True}

    async def op_motion_cancel(self, conn, id: int, **_):
        return any([await self._call(lambda c=c: c.cancel(id)) for c in self.server.arms.values()])

    # ------------------------------------------------------------------ ops: robot
    async def op_robot_home(self, conn, wait: bool = True, speed: float | None = None, duration: float | None = None, path: bool = False, reverse: bool = False, **_):
        """Both arms to Anvil's ready pose. ``path=True`` follows Anvil's homing waypoints;
        ``reverse=True`` is Anvil's dehoming (homing path backwards, ending at zero)."""
        coros = []
        for s in ARM_SIDES:
            c = self.server.arms[s]
            rows = np.asarray(c.desc.home_waypoints or [[*c.desc.home, c.desc.home_gripper]], dtype=float)
            if reverse:
                rows = rows[::-1]
            if path or reverse:
                gripper = float(rows[-1, 6])

                def start(c=c, rows=rows):
                    tr = retime(np.vstack([self._q_now(c), rows[:, :6]]), peak_vel=speed or _SPEED, peak_acc=_ACCEL)
                    m = c.start_trajectory(tr, self.server.backend.now())
                    return m.id, tr.duration, m.future

                async def go(c=c, start=start, gripper=gripper):
                    await self._call(lambda: c.set_gripper(gripper))
                    mid, dur, fut = await self._call(start)
                    return (await self._await_motion(fut, wait, dur * 3 + 10)) or {"motion_id": mid, "duration": dur}

                coros.append(go())
            else:
                await self._call(lambda c=c: c.set_gripper(c.desc.home_gripper))
                coros.append(self.op_arm_move_joints(conn, s, c.desc.home, duration=duration, speed=speed, wait=wait))
        res = await asyncio.gather(*coros)
        return {"left": res[0], "right": res[1]}

    # ------------------------------------------------------------------ ops: LeRobot
    async def op_action_send(self, conn, action, **_):
        names = self.server.desc.state_names()
        if isinstance(action, dict):
            vec = np.array([float(action[n]) for n in names])
        else:
            vec = np.asarray(action, dtype=float).reshape(-1)
            if vec.shape[0] != len(names):
                raise OpError("bad_request", f"action has {vec.shape[0]} values, expected {len(names)}: {names}")
        per = {s: {} for s in ARM_SIDES}
        for n, v in zip(names, vec):
            side, j = n.split("_", 1)
            per[side][j] = v

        def apply():
            for s in ARM_SIDES:
                c = self.server.arms[s]
                c.servo_joints(np.array([per[s][j] for j in c.desc.joint_names]))
                c.set_gripper(per[s][c.desc.gripper.joint])

        await self._call(apply)
        return True

    async def op_observation_get(self, conn, images: bool = True, depth: bool = False, encoding: str = "raw", **_):
        st = self.server.state
        names = self.server.desc.state_names()
        vals = []
        for n in names:
            side, j = n.split("_", 1)
            a = st.arm(side)
            vals.append(a.gripper.position if j.startswith("finger") else a.q[int(j[-1]) - 1])
        obs: dict[str, Any] = {"t": st.t, "observation.state": np.array(vals, dtype=np.float32), "names": names}
        if images:
            for name in self.server.desc.cameras:
                f = await self._read_camera(name, depth)
                data, enc = encode_image(f.rgb, encoding)
                obs[f"observation.images.{name}"] = data
                if depth and f.depth is not None:
                    obs[f"observation.depth.{name}"] = f.depth
            obs["encoding"] = enc if self.server.desc.cameras else "raw"
        return obs

    async def op_camera_read(self, conn, name: str, depth: bool = False, encoding: str = "raw", quality: int = 90, **_):
        if name not in self.server.desc.cameras:
            raise OpError("not_found", f"no camera {name!r}; have {sorted(self.server.desc.cameras)}")
        f = await self._read_camera(name, depth and "depth" in self.server.backend.capabilities)
        return frame_to_wire(f, encoding, quality)

    async def _read_camera(self, name: str, depth: bool):
        """One frame. Simulators render on the control thread (serialized with physics); real
        backends read on a worker thread, so a slow or missing camera never stalls motion."""
        srv = self.server
        if getattr(srv, "async_cameras", False):
            return await asyncio.to_thread(srv.read_camera, name, depth)
        be = srv.backend
        return await self._call(lambda: (be.render(), be.read_camera(name, depth=depth))[1])

    async def op_camera_add(self, conn, name: str, mount: str = "world", pose=None, width: int = 640, height: int = 480,
                            fx: float | None = None, fy: float | None = None, cx: float | None = None, cy: float | None = None,
                            hfov_deg: float | None = None, fps: float = 30.0, depth: bool = True, **_):
        """Add a camera: ``mount`` "world" or "follower_{l,r}_hand"; ``pose`` = optical frame
        (+z forward, +x right, +y down) in the mount frame, ``[x y z qx qy qz qw]``."""
        from ..description import CameraDescription

        if "cameras" not in self.server.backend.capabilities:
            raise OpError("unsupported", f"the {self.server.backend.kind} backend cannot add cameras")
        if name in self.server.desc.cameras:
            raise OpError("bad_request", f"camera {name!r} exists")
        if mount not in ("world", "follower_l_hand", "follower_r_hand"):
            raise OpError("bad_request", "mount must be world | follower_l_hand | follower_r_hand")
        p = pose.to_list() if isinstance(pose, Pose) else (list(map(float, pose)) if pose is not None else Pose().to_list())
        cd = CameraDescription(name=name, topic=f"/cam_{name}/image_raw/compressed", prim="", width=int(width), height=int(height), fps=float(fps),
                               hfov_deg=float(hfov_deg) if hfov_deg else 82.0, depth=bool(depth), mount=mount, fx=fx, fy=fy, cx=cx, cy=cy,
                               mount_pose=p, added=True)
        await self._call(lambda: self.server.backend.add_camera(cd))
        self.server.desc.cameras[name] = cd
        self.server.emit({"type": "camera_added", "camera": cd.to_wire()})
        return cd.to_wire()

    async def op_camera_remove(self, conn, name: str, **_):
        cd = self.server.desc.cameras.get(name)
        if cd is None or not cd.added:
            raise OpError("not_found", f"no runtime camera {name!r}")
        await self._call(lambda: self.server.backend.remove_camera(name))
        self.server.desc.cameras.pop(name, None)
        return True

    # ------------------------------------------------------------------ ops: world
    def _need(self, cap: str):
        if cap not in self.server.backend.capabilities:
            raise OpError("unsupported", f"the {self.server.backend.kind} backend has no {cap} API")

    async def op_world_list(self, conn, **_):
        self._need("world")
        return [p.to_wire() for p in await self._call(self.server.backend.world_list)]

    async def op_world_spawn(self, conn, name: str, kind: str = "box", **kw):
        self._need("world")
        spec = PropSpec(name=name, kind=kind, **{k: v for k, v in kw.items() if k in PropSpec.__dataclass_fields__})
        if isinstance(spec.pose, Pose):
            spec.pose = spec.pose.to_list()
        return (await self._call(lambda: self.server.backend.world_spawn(spec))).to_wire()

    async def op_world_remove(self, conn, name: str, **_):
        self._need("world")
        await self._call(lambda: self.server.backend.world_remove(name))
        return True

    async def op_world_set_pose(self, conn, name: str, pose, **_):
        self._need("world")
        p = Pose.from_list(pose)
        await self._call(lambda: self.server.backend.world_set_pose(name, p))
        return True

    async def op_world_reset(self, conn, **_):
        self._need("world")
        await self._call(self.server.backend.world_reset)
        return True

    async def op_world_fluid(self, conn, container: str, **_):
        self._need("world")
        return await self._call(lambda: self.server.backend.world_fluid(container))

    # ------------------------------------------------------------------ ops: sim
    async def op_sim_info(self, conn, **_):
        return self.server.info()

    async def op_sim_step(self, conn, n: int = 1, timeout: float = 120.0, **_):
        self._need("sim")
        srv = self.server
        if srv.clock.mode != "paused":
            raise OpError("bad_request", "sim.step needs paused mode (sim.mode paused)")
        from concurrent.futures import Future

        fut: Future = Future()
        fut.set_running_or_notify_cancel()

        def go():
            srv.clock.pending_steps += int(n)
            srv.clock.step_futures.append(fut)

        await self._call(go)
        return await asyncio.wait_for(asyncio.wrap_future(fut), timeout)

    async def op_sim_mode(self, conn, mode: str | None = None, rate: float | None = None, **_):
        self._need("sim")
        if mode is not None and mode not in ("realtime", "fast", "paused"):
            raise OpError("bad_request", "mode must be realtime | fast | paused")

        def go():
            if mode is not None:
                self.server.clock.mode = mode
            if rate is not None:
                self.server.clock.rate = float(rate)
            return self.server.info()

        return await self._call(go)

    async def op_sim_reset(self, conn, seed: int | None = None, home: bool = True, **_):
        self._need("sim")
        srv = self.server

        def go():
            srv.clock.seed = seed
            srv.backend.reset(seed)
            for s, c in srv.arms.items():
                c.stop()
                if home:
                    q, g = srv.home_targets()[s]
                    srv.backend.set_joint_state(s, q, g)
                    c.q_target = q.copy()
                    c.gripper_target = g
                    c.last = None
            return srv.info()

        return await self._call(go)

    # ------------------------------------------------------------------ ops: recording
    def _recorder(self):
        rec = next((p for p in self.server.plugins if type(p).__name__ == "Recorder"), None)
        if rec is None:
            from ..record.recorder import Recorder

            rec = Recorder()
            self.server.plugins.append(rec)
            rec.start(self.server)
        return rec

    async def op_record_start(self, conn, root: str, task: str = "", fps: float | None = None, repo_id: str = "local/openyam_bench",
                              cameras: list | None = None, format: str = "lerobot", session: str = "session", mcap_root: str | None = None, **_):
        rec = self._recorder()
        return await self._call(lambda: rec.begin(root=root, task=task, fps=fps, repo_id=repo_id, cameras=cameras, format=format,
                                                  session=session, mcap_root=mcap_root))

    async def op_record_stop(self, conn, save: bool = True, timeout: float = 600.0, **_):
        rec = self._recorder()
        fut = await self._call(lambda: rec.end(save=save))
        return await asyncio.wait_for(asyncio.wrap_future(fut), timeout)

    async def op_record_status(self, conn, **_):
        return self._recorder().status()
