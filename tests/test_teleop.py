"""Teleop: clutch/frame/gripper math, keyboard + SpaceMouse logic, Quest WebXR plugin end to end."""

from __future__ import annotations

import asyncio
import json
import urllib.request

import numpy as np
import pytest

from openyam_bench.description import GripperDescription, default_description
from openyam_bench.geometry import Pose, matrix_to_quat, rpy_to_matrix
from openyam_bench.server.core import BenchServer
from openyam_bench.server.mock import MockBackend
from openyam_bench.teleop import ClutchMapper, KeyboardTeleop, QuestTeleop, SpaceMouseTeleop, WebXRFrame, gripper_position
from openyam_bench.teleop.keyboard import split_keys

T0 = Pose.from_xyz_rpy(0.3, -0.3, 0.4, roll=0.2, yaw=-1.0)


# ---------------------------------------------------------------------- mapping
def test_clutch_engage_move_release_and_reengage():
    m = ClutchMapper()
    c0 = Pose((1.0, 2.0, 3.0))
    assert m.update(False, c0, T0) is None and not m.engaged
    assert m.update(True, c0, T0).is_close(T0)  # engage: target = current TCP, no jump
    t = m.update(True, c0.translated(0.05, -0.02, 0.01), T0.translated(0.5))  # TCP T0 captured at press
    assert np.allclose(t.position, T0.position + [0.05, -0.02, 0.01])
    assert np.allclose(t.quat, T0.quat)
    assert m.update(False, c0.translated(1.0), T0) is None and not m.engaged
    assert m.target.is_close(t)  # held on release
    t1 = Pose((0.2, 0.1, 0.5))
    assert m.update(True, Pose((9.0, 9.0, 9.0)), t1).is_close(t1)  # re-engage elsewhere: recapture


def test_clutch_scale_rotation_and_align():
    A = WebXRFrame().R
    m = ClutchMapper(scale=2.0, align=A)
    c0 = Pose((0.1, 1.2, -0.3), Pose.from_xyz_rpy(roll=0.3, pitch=0.2).quat)
    m.update(True, c0, T0)
    yaw = np.radians(30)
    # move 5 cm along WebXR -z (forward) and turn the controller 30 deg about WebXR +y (up), in place
    c = Pose(c0.position + [0, 0, -0.05], matrix_to_quat(rpy_to_matrix(0, yaw, 0) @ c0.rotation))
    t = m.update(True, c, T0)
    assert np.allclose(t.position, T0.position + [0.10, 0, 0], atol=1e-9)  # scale 2 -> 10 cm along world +x
    assert np.allclose(t.rotation, rpy_to_matrix(0, 0, yaw) @ T0.rotation, atol=1e-9)  # yaw about world z
    assert ClutchMapper(rotation=False, align=A).update(True, c0, T0).is_close(T0)


def test_clutch_reset_needs_release_and_tracking_loss_releases():
    m = ClutchMapper()
    m.update(True, Pose(), T0)
    m.reset()
    assert m.update(True, Pose(), T0) is None and not m.engaged  # still held after reset: ignored
    m.update(False, Pose(), T0)
    assert m.update(True, Pose(), T0) is not None
    assert m.update(True, None, T0) is None and not m.engaged  # tracking lost


def test_webxr_frame_axes():
    f = WebXRFrame()
    assert np.allclose(f.vector([0, 0, -1]), [1, 0, 0])  # forward
    assert np.allclose(f.vector([1, 0, 0]), [0, -1, 0])  # right
    assert np.allclose(f.vector([0, 1, 0]), [0, 0, 1])  # up
    assert np.isclose(np.linalg.det(f.R), 1.0)
    p = f.pose(Pose((0.1, 1.5, -0.4), Pose.from_xyz_rpy(pitch=0.5).quat))  # WebXR "pitch" = about +y = up
    assert np.allclose(p.position, [0.4, -0.1, 1.5])
    assert np.allclose(p.rotation, rpy_to_matrix(0, 0, 0.5))  # -> yaw about world z
    assert np.allclose(WebXRFrame(yaw=np.pi).vector([0, 0, -1]), [-1, 0, 0])  # facing the robot


def test_gripper_position_unclamped():
    g = GripperDescription()
    assert gripper_position(0.0, g) == pytest.approx(0.05)
    assert gripper_position(1.0, g) == pytest.approx(-0.003)
    assert gripper_position(0.5, g) == pytest.approx(0.0235)
    assert gripper_position(1.5, g) == pytest.approx(0.05 - 1.5 * 0.053)  # no clamp (NO LIMITS)


# ---------------------------------------------------------------------- keyboard / spacemouse
def _targets():
    return {"left": Pose((0.3, 0.3, 0.4)), "right": Pose((0.3, -0.3, 0.4))}


def test_keyboard_actions():
    k = KeyboardTeleop(_targets())
    a = k.handle("w")
    assert a.kind == "move" and a.arms == ("left",)
    assert np.allclose(k.targets["left"].position, [0.31, 0.3, 0.4])
    assert np.allclose(k.targets["right"].position, [0.3, -0.3, 0.4])
    assert k.handle("b").arms == ("left", "right")
    k.handle("q")
    k.handle("d")
    assert np.allclose(k.targets["right"].position, [0.3, -0.31, 0.41])
    assert k.handle("2").arms == ("right",)
    k.handle("j")
    assert np.allclose(k.targets["right"].rpy, [0, 0, np.radians(5)])
    k.handle("i")
    assert np.allclose(k.targets["right"].rotation, rpy_to_matrix(0, np.radians(5), 0) @ rpy_to_matrix(0, 0, np.radians(5)))
    assert k.handle(" ").kind == "gripper" and k.closed == {"left": False, "right": True}
    assert k.handle("[").kind == "step" and k.lin_step == pytest.approx(0.005)
    k.handle("]")
    k.handle("]")
    assert k.lin_step == pytest.approx(0.02) and k.ang_step == pytest.approx(np.radians(10))
    assert k.handle("h").kind == "home"
    assert k.handle("\x1b").kind == "quit" and k.handle("\x03").kind == "quit"
    assert k.handle("z").kind == "none"
    assert "arm=right" in k.status()


def test_split_keys():
    assert split_keys("w\x1b[Aq\x1bOBs") == ["w", "q", "s"]
    assert split_keys("\x1b") == ["\x1b"]
    assert split_keys("a\x1b[1;5Cb") == ["a", "b"]


def test_spacemouse_integration_and_buttons():
    s = SpaceMouseTeleop(_targets(), lin_speed=0.15, ang_speed=0.8)
    acts = s.step([1, 0, -0.5, 0, 0, 0], [0, 0], 0.1)
    assert [a.kind for a in acts] == ["move"]
    assert np.allclose(s.targets["left"].position, [0.315, 0.3, 0.3925])
    s.step([0, 0, 0, 0, 0, 1], [0, 0], 0.5)
    assert np.allclose(s.targets["left"].rpy, [0, 0, 0.4])
    assert s.step([0.01] * 6, [0, 0], 0.1) == []  # inside the deadband
    assert [a.kind for a in s.step([0] * 6, [1, 0], 0.01)] == ["gripper"] and s.closed["left"]
    assert s.step([0] * 6, [1, 0], 0.01) == []  # held: no repeat
    acts = s.step([1, 0, 0, 0, 0, 0], [0, 1], 0.01)
    assert [a.kind for a in acts] == ["select"] and s.arm == "right"


# ---------------------------------------------------------------------- Quest plugin end to end
@pytest.fixture(scope="module")
def server():
    plugin = QuestTeleop()
    srv = BenchServer(MockBackend(default_description()), host="127.0.0.1", port=0, plugins=[plugin])
    srv.run_in_thread()
    yield srv, plugin
    srv.stop()


class _Client:
    def __init__(self, ws):
        self.ws, self.id = ws, 0

    async def req(self, op: str, **args):
        self.id += 1
        await self.ws.send(json.dumps({"id": self.id, "op": op, "args": args}))
        while True:
            m = json.loads(await asyncio.wait_for(self.ws.recv(), 10))
            if m.get("id") == self.id:
                assert m["ok"], m
                return m["result"]


def _hand(pose, grip=0.0, trigger=0.0, **buttons):
    return {"pose": pose, "grip": grip, "trigger": trigger, "buttons": buttons}


async def test_quest_webxr_end_to_end(server):
    from websockets.asyncio.client import connect

    srv, plugin = server
    port = srv.net.bound_port
    async with connect(f"ws://127.0.0.1:{port}/") as ws:
        c = _Client(ws)
        await c.req("hello", protocol="openyam-bench/1")
        st0 = await c.req("state.get")
        r0, l0 = Pose.from_list(st0["right"]["tcp"]), Pose.from_list(st0["left"]["tcp"])
        c0 = np.array([0.2, 1.1, -0.35])
        quat = [0.0, 0.0, 0.0, 1.0]
        res = await c.req("teleop.quest", right=_hand([*c0, *quat]), left=_hand(None), t=0.0)
        assert res["engaged"] == {"left": False, "right": False}
        for i in range(21):  # grip held, move the controller 5 cm forward (WebXR -z), trigger pressed
            p = c0 + [0.0, 0.0, -0.05 * i / 20]
            res = await c.req("teleop.quest", right=_hand([*p, *quat], grip=1.0, trigger=1.0), left=_hand(None), t=i * 0.011)
            await asyncio.sleep(0.01)
        assert res["engaged"]["right"] and not res["engaged"]["left"]
        assert res["gripper"]["right"] == pytest.approx(-0.003)
        await asyncio.sleep(0.4)
        st = await c.req("state.get")
        r1 = Pose.from_list(st["right"]["tcp"])
        d = r1.position - r0.position
        assert d[0] == pytest.approx(0.05, abs=0.003) and abs(d[1]) < 0.003 and abs(d[2]) < 0.003  # world +x
        assert r1.distance(r0)[1] < 0.02
        assert Pose.from_list(st["left"]["tcp"]).distance(l0)[0] < 1e-4
        assert st["right"]["gripper"]["target"] == pytest.approx(-0.003)
        assert st["right"]["gripper"]["position"] < 0.02
        assert plugin.last_targets["right"].position[0] == pytest.approx(r0.position[0] + 0.05, abs=1e-6)

        # release the clutch and move the controller back: the arm holds
        await c.req("teleop.quest", right=_hand([*c0, *quat], grip=0.0), left=_hand(None))
        await asyncio.sleep(0.2)
        r2 = Pose.from_list((await c.req("state.get"))["right"]["tcp"])
        assert r2.distance(r1)[0] < 1e-3
        status = await c.req("teleop.status")
        assert status["engaged"]["right"] is False and status["frames"] >= 23 and "right" in status["targets"]

        # Y (left controller) re-homes; a grip still held must not re-engage until released
        await c.req("teleop.quest", right=_hand([*c0, *quat], grip=1.0), left=_hand(None, y=True))
        for _ in range(100):
            status = await c.req("teleop.status")
            if status["last_event"]:
                break
            await asyncio.sleep(0.02)
        assert status["last_event"] == {"type": "teleop", "action": "home", "ok": True}
        res = await c.req("teleop.quest", right=_hand([*c0, *quat], grip=1.0), left=_hand(None, y=False))
        assert res["engaged"]["right"] is False
        # A without a record_root reports instead of failing the stream
        await c.req("teleop.quest", right=_hand([*c0, *quat], a=True), left=_hand(None))
        await asyncio.sleep(0.1)
        status = await c.req("teleop.status")
        assert status["last_event"]["action"] == "record_start" and status["last_event"]["ok"] is False


def test_teleop_page_served(server):
    srv, _ = server
    with urllib.request.urlopen(f"http://127.0.0.1:{srv.net.bound_port}/teleop", timeout=10) as r:
        body = r.read().decode()
        assert r.status == 200 and any(v.startswith("text/html") for v in r.headers.get_all("Content-Type"))
    assert "teleop.quest" in body and "immersive-vr" in body and "adb reverse tcp:8765 tcp:8765" in body
    assert "<script src=" not in body and "https://" not in body.split("<script>")[1]  # self-contained
