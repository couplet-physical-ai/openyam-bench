"""Test-only stand-ins for the portal's collaborators (runtime, bench, capture, Jane, doctor).

These live under tests/ on purpose: the portal itself never ships fakes. Each fake records
the calls it receives so tests can assert exactly what reached the "robot"."""

from __future__ import annotations

import threading
import time
from pathlib import Path
from types import SimpleNamespace
from typing import Any

SIDES = ("left", "right")
HOME = [0.0, 0.55, 0.573, 0.2, 0.0, 0.0]
HOME_GRIPPER = 0.044


class Clock:
    def __init__(self, t: float = 1000.0):
        self.t = t

    def __call__(self) -> float:
        return self.t

    def advance(self, dt: float) -> None:
        self.t += dt


class FakeMotion:
    def __init__(self, bench: "FakeBench", side: str, mid: int, duration: float):
        self.bench, self.arm, self.id, self.duration = bench, side, mid, duration

    def wait(self, timeout: float | None = None) -> dict:
        end = time.monotonic() + (timeout if timeout is not None else 5.0)
        while time.monotonic() < end:
            st = self.bench.arm_state[self.arm]
            if st["motion_id"] != self.id:
                if self.id in self.bench.preempted:
                    raise RuntimeError(f"[cancelled] motion {self.id} preempted by stop")
                return {"motion_id": self.id, "duration": self.duration}
            if self.bench.auto_finish:
                self.bench.finish(self.arm)
            time.sleep(0.005)
        raise TimeoutError("motion wait timed out")

    def cancel(self) -> bool:
        self.bench.arms[self.arm].stop()
        return True


class FakeGripper:
    def __init__(self, bench: "FakeBench", side: str):
        self.bench, self.side = bench, side

    @property
    def state(self):
        return self.bench.gripper_state(self.side)

    @property
    def position(self) -> float:
        return self.state.position

    @property
    def width(self) -> float:
        return 2 * self.state.position

    @property
    def grasped(self) -> bool:
        return self.state.grasped

    def set(self, position: float, *, torque: float | None = None, wait: bool = True, timeout: float = 3.0) -> dict:
        self.bench.record("gripper.set", self.side, float(position), wait=wait)
        g = self.bench.grip[self.side]
        g["target"] = float(position)
        if self.bench.gripper_instant:
            g["position"] = float(position)
        return {"target": float(position)}

    def open(self, *, wait: bool = True, timeout: float = 3.0) -> dict:
        self.bench.record("gripper.open", self.side, wait=wait)
        return self.set(0.05, wait=wait)

    def close(self, *, torque: float | None = None, wait: bool = True, timeout: float = 3.0) -> dict:
        self.bench.record("gripper.close", self.side, wait=wait)
        return self.set(-0.003, wait=wait)


class FakeArm:
    def __init__(self, bench: "FakeBench", side: str):
        self.bench, self.side = bench, side
        self.gripper = FakeGripper(bench, side)

    @property
    def state(self):
        return self.bench.state.arm(self.side)

    @property
    def q(self):
        return list(self.bench.arm_state[self.side]["q"])

    @property
    def description(self):
        return self.bench.description.arms[self.side]

    def move_joints(self, q, *, duration=None, speed=None, accel=None, wait=True):
        self.bench.record("move_joints.begin", self.side)
        gate = self.bench.move_gate
        if gate is not None:
            self.bench.move_entered.set()
            gate.wait(5.0)
        mid = self.bench.next_id()
        dur = float(duration if duration is not None else 1.0)
        self.bench.record("move_joints", self.side, [float(v) for v in q], duration=duration, speed=speed, wait=wait)
        st = self.bench.arm_state[self.side]
        st["motion_id"], st["mode"], st["target"] = mid, "trajectory", [float(v) for v in q]
        m = FakeMotion(self.bench, self.side, mid, dur)
        return m if not wait else m.wait()

    def move_to(self, pose, **kw):
        return self.move_joints(self.q, **kw)

    def servo(self, q):
        self.bench.record("servo", self.side, list(q))

    def stop(self):
        self.bench.record("stop", self.side)
        st = self.bench.arm_state[self.side]
        if st["motion_id"] is not None:
            self.bench.preempted.add(st["motion_id"])
        st["motion_id"], st["mode"] = None, "hold"
        st["target"] = list(st["q"])

    def fk(self, q, frame="world"):
        return ("fk", tuple(q))


class FakeBench:
    """Records every command; motions finish only when ``finish(side)`` is called (or
    immediately on wait when ``auto_finish``)."""

    def __init__(self):
        self.calls: list[tuple] = []
        self._lock = threading.Lock()
        self._ids = 0
        self.preempted: set[int] = set()
        self.auto_finish = True
        self.gripper_instant = True
        self.move_gate: threading.Event | None = None
        self.move_entered = threading.Event()
        self.arm_state = {s: {"q": [0.1 * (i + 1) for i in range(6)], "target": [0.1 * (i + 1) for i in range(6)], "mode": "hold", "motion_id": None} for s in SIDES}
        self.grip = {s: {"position": 0.044, "target": 0.044, "velocity": 0.0, "grasped": False} for s in SIDES}
        gd = SimpleNamespace(open=0.05, closed=-0.003, error_threshold=0.002)
        self.description = SimpleNamespace(arms={s: SimpleNamespace(home=list(HOME), home_gripper=HOME_GRIPPER, gripper=gd) for s in SIDES})
        self.left = FakeArm(self, "left")
        self.right = FakeArm(self, "right")
        self.arms = {"left": self.left, "right": self.right}
        self.backend = "mock"
        self.simulated = True
        self.closed = False
        self.aio = object()

    def record(self, *call, **kw) -> None:
        with self._lock:
            self.calls.append((*call, kw) if kw else call)

    def names(self) -> list[str]:
        with self._lock:
            return [c[0] for c in self.calls]

    def motion_calls(self) -> list[tuple]:
        with self._lock:
            return [c for c in self.calls if c[0] in ("move_joints", "gripper.set", "servo")]

    def next_id(self) -> int:
        with self._lock:
            self._ids += 1
            return self._ids

    def finish(self, side: str) -> None:
        st = self.arm_state[side]
        if st["motion_id"] is not None:
            st["q"] = list(st["target"])
            st["motion_id"], st["mode"] = None, "hold"

    def gripper_state(self, side: str):
        g = self.grip[side]
        return SimpleNamespace(position=g["position"], target=g["target"], velocity=g["velocity"], grasped=g["grasped"])

    def _arm_ns(self, side: str):
        st = self.arm_state[side]
        return SimpleNamespace(q=list(st["q"]), q_target=list(st["target"]), mode=st["mode"], motion_id=st["motion_id"], gripper=self.gripper_state(side))

    @property
    def state(self):
        arms = {s: self._arm_ns(s) for s in SIDES}
        return SimpleNamespace(arm=lambda side: arms[side], left=arms["left"], right=arms["right"])

    def refresh(self):
        self.record("refresh")
        return self.state

    def home(self, *, speed=None, path=False, wait=True):
        out = {}
        for s in SIDES:
            m = self.arms[s].move_joints(HOME, speed=speed, wait=False)
            out[s] = {"motion_id": m.id, "duration": m.duration}
        return out

    def start_recording(self, *a, **kw):
        self.record("start_recording")

    def close(self):
        self.closed = True


class FakeRuntime:
    def __init__(self, bench: FakeBench | None = None, *, mode: str = "mock", epoch: str = "epoch-1"):
        self.fake_bench = bench if bench is not None else FakeBench()
        self.connected = True
        self.mode = mode
        self.epoch = epoch
        self.detail = ""
        self.fresh = {"top": True, "wrist_l": True, "wrist_r": True}
        self.started = 0
        self.closed = 0
        self.reconnects = 0
        self.bench_reads = 0
        self.extra: dict[str, Any] = {}

    def start(self) -> None:
        self.started += 1

    def close(self) -> None:
        self.closed += 1

    def reconnect(self) -> None:
        self.reconnects += 1
        self.epoch = f"epoch-{self.reconnects + 1}"

    def snapshot(self) -> dict:
        arms = {}
        if self.connected:
            for s in SIDES:
                st = self.fake_bench.arm_state[s]
                g = self.fake_bench.grip[s]
                arms[s] = {"q": list(st["q"]), "dq": [0.0] * 6, "tau": [0.0] * 6, "q_target": list(st["target"]),
                           "tcp": [0.3, 0.3, 0.2, 0, 0, 0, 1], "tcp_base": [0.2, 0, 0.2, 0, 0, 0, 1],
                           "gripper": {"position": g["position"], "velocity": 0.0, "effort": 0.0, "target": g["target"], "grasped": g["grasped"]},
                           "mode": st["mode"], "motion_id": st["motion_id"]}
        cams = [{"name": n, "live": self.connected and self.fresh[n], "age_ms": 12.0 if self.fresh[n] else None, "seq": 7,
                 "width": 640, "height": 480} for n in ("top", "wrist_l", "wrist_r")]
        snap = {"connected": self.connected, "mode": self.mode, "epoch": self.epoch if self.connected else "", "detail": self.detail,
                "arms": arms, "seq": 42, "cameras": cams}
        snap.update(self.extra)
        return snap

    @property
    def bench(self):
        self.bench_reads += 1
        return self.fake_bench if self.connected else None

    def frame(self, name: str):
        return None

    def jpeg(self, name: str) -> bytes | None:
        if not self.connected or not self.fresh.get(name):
            return None
        return b"\xff\xd8\xff\xe0fake-jpeg-" + name.encode() + b"\xff\xd9"

    def sample(self):
        return None


class FakeCapture:
    def __init__(self, root: Path):
        self.root = Path(root)
        self.calls: list[tuple] = []
        self.session: dict | None = None
        self.items: dict[str, dict] = {
            "ds-1": {"id": "ds-1", "task": "pour", "started_at": 1.0, "frames": 10, "gaps": 0, "bytes": 1234, "status": "complete",
                     "mode": "mock", "detail": "", "archived": False},
        }

    def start(self, task: str) -> dict:
        if self.session is not None:
            raise RuntimeError("already recording")
        self.calls.append(("start", task))
        self.session = {"id": "ds-2", "task": task, "started_at": 2.0, "frames": 0, "gaps": 0, "status": "recording", "detail": ""}
        return dict(self.session)

    def stop(self) -> dict:
        self.calls.append(("stop",))
        if self.session is None:
            raise RuntimeError("not recording")
        s, self.session = self.session, None
        return {**s, "status": "saving"}

    def snapshot(self):
        return dict(self.session) if self.session else None

    def datasets(self) -> list[dict]:
        return [dict(v) for v in self.items.values()]

    def archive(self, dataset_id: str, archived: bool) -> None:
        if dataset_id not in self.items:
            raise KeyError(dataset_id)
        self.calls.append(("archive", dataset_id, archived))
        self.items[dataset_id]["archived"] = archived

    def export(self, dataset_id: str) -> Path:
        if dataset_id not in self.items:
            raise KeyError(dataset_id)
        import zipfile

        p = self.root / f"{dataset_id}.zip"
        with zipfile.ZipFile(p, "w") as z:
            z.writestr("manifest.json", '{"id": "%s"}' % dataset_id)
        return p

    def close(self) -> None:
        self.calls.append(("close",))


class FakeJane:
    """Module-like: catalog/identity/run/reply. ``behavior`` picks what ``run`` does."""

    def __init__(self):
        self.behavior = "move_once"
        self.replies: list[tuple[str, dict]] = []
        self.runs: list[str] = []
        self.started = threading.Event()
        self.release = threading.Event()
        self.errors: list[BaseException] = []
        self.bench_seen: Any = None

    def identity(self) -> dict:
        return {"library": "jane-test", "harness": "unit", "ready": True, "detail": "test double"}

    def catalog(self) -> list[dict]:
        return [
            {"id": "wave", "title": "Wave", "description": "move one joint", "available": True, "reason": ""},
            {"id": "pour", "title": "Pour", "description": "needs props", "available": False, "reason": "props missing"},
        ]

    def run(self, task, bench, frame, cancelled, emit):
        self.runs.append(task)
        self.bench_seen = bench
        emit(f"starting {task}")
        if self.behavior == "move_once":
            r = bench.left.move_joints([0.0] * 6, duration=0.5)
            emit("moved")
            return {"success": True, "detail": "done", "evidence": {"motion": r}}
        if self.behavior == "loop_until_cancel":
            self.started.set()
            n = 0
            try:
                while not cancelled():
                    bench.left.move_joints([0.01 * n] * 6, duration=0.2, wait=False)
                    n += 1
                    time.sleep(0.01)
                    if n > 2000:
                        break
                # a misbehaving task that keeps commanding after cancellation must be refused
                bench.left.move_joints([9.0] * 6, duration=0.2, wait=False)
            except BaseException as e:  # noqa: BLE001
                self.errors.append(e)
                raise
            return {"success": False, "detail": "loop ended"}
        if self.behavior == "block":
            self.started.set()
            self.release.wait(5.0)
            return {"success": True, "detail": "released"}
        if self.behavior == "raise":
            raise ValueError("planner exploded")
        if self.behavior == "bad_result":
            return "not a dict"
        raise AssertionError(self.behavior)

    def reply(self, message: str, context: dict) -> str:
        self.replies.append((message, context))
        return f"echo: {message}"


class FakeDoctor:
    def __init__(self):
        self.calls: list[dict] = []

    def __call__(self, *, config, host=None, scan=False, fix=False, mapping=None) -> dict:
        self.calls.append({"config": config, "host": host, "scan": scan, "fix": fix, "mapping": mapping})
        return {"ready": False, "host": host, "port": 9090, "arms": {"left": False, "right": False},
                "cameras": {"wrist_l": None, "wrist_r": None, "top": None}, "topics": [],
                "checks": [{"name": "rosbridge", "status": "error", "detail": "no answer"}], "candidates": []}


def wait_for(pred, timeout: float = 3.0, step: float = 0.01) -> bool:
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if pred():
            return True
        time.sleep(step)
    return bool(pred())
