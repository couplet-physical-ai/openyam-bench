"""Terminal keyboard teleop (no X server: raw tty stdin + non-blocking ``select``).

Keys (world frame: x forward, y left, z up; rotations about world axes through the TCP)::

    1 / 2 / b   select left / right / both arms
    w / s       x + / -          i / k   pitch + / -
    a / d       y + / -          j / l   yaw + / -
    q / e       z + / -          u / o   roll + / -
    space       toggle gripper   h       home both arms
    [ / ]       halve / double the step size
    ESC, ctrl-c quit

Each key press moves the arm's integrated TCP target by one step and the target is streamed
with ``servo_to``. NO LIMITS (CONTRACT): targets are not clamped or bounded.
"""

from __future__ import annotations

import os
import select
import sys
import time
from dataclasses import dataclass, field

import numpy as np

from ..description import ARM_SIDES
from ..geometry import Pose

__all__ = ["KeyboardTeleop", "Action", "split_keys", "run_keyboard"]

_MOVES: dict[str, tuple[int, float]] = {  # key -> (axis index into [x y z roll pitch yaw], sign)
    "w": (0, 1.0), "s": (0, -1.0),
    "a": (1, 1.0), "d": (1, -1.0),
    "q": (2, 1.0), "e": (2, -1.0),
    "u": (3, 1.0), "o": (3, -1.0),
    "i": (4, 1.0), "k": (4, -1.0),
    "j": (5, 1.0), "l": (5, -1.0),
}
_SELECT = {"1": ("left",), "2": ("right",), "b": ARM_SIDES}
_QUIT = {"\x1b", "\x03"}
_HELP = (
    "keyboard teleop: 1/2/b arm  w/s x  a/d y  q/e z  i/k pitch  j/l yaw  u/o roll  "
    "space gripper  h home  [/] step  ESC quit"
)


@dataclass(frozen=True)
class Action:
    """What a key asks for. ``kind``: move | gripper | home | select | step | quit | none."""

    kind: str
    arms: tuple[str, ...] = ()


@dataclass
class KeyboardTeleop:
    """Key -> command logic (pure). Holds the per-arm TCP targets and gripper toggles."""

    targets: dict[str, Pose]
    lin_step: float = 0.01  # m per key press
    ang_step: float = np.radians(5.0)  # rad per key press
    selected: tuple[str, ...] = ("left",)
    closed: dict[str, bool] = field(default_factory=lambda: {s: False for s in ARM_SIDES})

    def handle(self, key: str) -> Action:
        """Apply one key and return the resulting :class:`Action`."""
        if key in _QUIT:
            return Action("quit")
        k = key.lower()
        if k in _SELECT:
            self.selected = tuple(_SELECT[k])
            return Action("select", self.selected)
        if k in _MOVES:
            axis, sign = _MOVES[k]
            for s in self.selected:
                self.targets[s] = self._step(self.targets[s], axis, sign)
            return Action("move", self.selected)
        if k == " ":
            for s in self.selected:
                self.closed[s] = not self.closed[s]
            return Action("gripper", self.selected)
        if k == "h":
            return Action("home", ARM_SIDES)
        if k in ("[", "]"):
            f = 0.5 if k == "[" else 2.0
            self.lin_step *= f
            self.ang_step *= f
            return Action("step")
        return Action("none")

    def _step(self, pose: Pose, axis: int, sign: float) -> Pose:
        if axis < 3:
            d = np.zeros(3)
            d[axis] = sign * self.lin_step
            return pose.translated(*d)
        rpy = np.zeros(3)
        rpy[axis - 3] = sign * self.ang_step
        return pose.rotated(*rpy, local=False)

    def status(self) -> str:
        """One-line status."""
        parts = [f"arm={'+'.join(self.selected)}", f"step={self.lin_step * 1000:.1f}mm/{np.degrees(self.ang_step):.1f}deg"]
        for s in ARM_SIDES:
            p = self.targets[s].position
            parts.append(f"{s[0].upper()}[{p[0]:+.3f} {p[1]:+.3f} {p[2]:+.3f}] {'closed' if self.closed[s] else 'open'}")
        return "  ".join(parts)


def split_keys(data: str) -> list[str]:
    """Split a burst of raw tty input into keys, dropping escape sequences (arrows etc.).

    A lone ESC is kept (it quits); ``ESC [ ...`` / ``ESC O x`` sequences are discarded.
    """
    keys: list[str] = []
    i = 0
    while i < len(data):
        if data.startswith("\x1b[", i):  # CSI: parameters, then a final byte @..~
            j = i + 2
            while j < len(data) and not "@" <= data[j] <= "~":
                j += 1
            i = j + 1
        elif data.startswith("\x1bO", i) and i + 2 < len(data):  # SS3: one more byte
            i += 3
        else:
            keys.append(data[i])
            i += 1
    return keys


def run_keyboard(bench, rate_hz: float = 50.0) -> None:
    """Drive ``bench`` (a sync :class:`~openyam_bench.Bench`) from the terminal until ESC/ctrl-c."""
    import termios
    import tty

    if not sys.stdin.isatty():
        raise RuntimeError("keyboard teleop needs an interactive terminal on stdin")
    st = bench.refresh()
    tele = KeyboardTeleop({s: st.arm(s).tcp for s in ARM_SIDES})
    for s in ARM_SIDES:
        g = bench.description.arms[s].gripper
        tele.closed[s] = st.arm(s).gripper.target < (g.open + g.closed) / 2
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    period = 1.0 / rate_hz
    print(_HELP, flush=True)
    try:
        tty.setcbreak(fd)
        while True:
            t0 = time.monotonic()
            dirty: set[str] = set()
            quit_ = False
            ready, _, _ = select.select([fd], [], [], period)
            if ready:
                for key in split_keys(os.read(fd, 64).decode(errors="ignore")):
                    a = tele.handle(key)
                    if a.kind == "quit":
                        quit_ = True
                        break
                    if a.kind == "move":
                        dirty.update(a.arms)
                    elif a.kind == "gripper":
                        for s in a.arms:
                            g = bench.description.arms[s].gripper
                            bench.arms[s].gripper.set(g.closed if tele.closed[s] else g.open, wait=False)
                    elif a.kind == "home":
                        bench.home()
                        st = bench.refresh()
                        tele.targets = {s: st.arm(s).tcp for s in ARM_SIDES}
                        dirty.clear()
            if quit_:
                break
            for s in dirty:
                bench.arms[s].servo_to(tele.targets[s])
            sys.stdout.write("\r\x1b[2K" + tele.status())
            sys.stdout.flush()
            time.sleep(max(0.0, period - (time.monotonic() - t0)))
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        sys.stdout.write("\n")
