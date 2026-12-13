"""``yam``: command line for the OpenYAM bench (sim or real).

    yam serve [--backend isaac|mock|anvil] ...   run a bench server (Isaac: on the GPU box)
    yam status    [-t TARGET]                    arms, grippers, sim clock
    yam home      [-t TARGET] [--path|--dehome]  Anvil ready pose (or homing path / dehoming)
    yam jog       [-t TARGET] --arm left --dz -0.02 | --joint 3 --delta 0.1 | --gripper open
    yam snapshot  [-t TARGET] --camera top out.png
    yam record    [-t TARGET] ROOT --task "pour water" --seconds 20
    yam replay    [-t TARGET] DATASET [--episode N]
    yam teleop    [-t TARGET] keyboard|spacemouse|quest
    yam policy    [-t TARGET] CHECKPOINT [--task ...] [--seconds 30]

TARGET: ``gpu-box``, ``ssh://gpu-box``, ``host:8765``, ``mock://``, ``anvil://<devbox-ip>``
(default ``$OPENYAM_BENCH`` or ``mock://``).
"""

from __future__ import annotations

import argparse
import json
import logging
import sys
import time

import numpy as np

__all__ = ["main"]


def _connect(args):
    import openyam_bench as yam

    return yam.connect(args.target)


# ---------------------------------------------------------------------- serve
def cmd_serve(args) -> int:
    from .description import default_description
    from .server.core import BenchServer

    plugins = []
    if args.backend == "isaac":
        from .server.isaac import IsaacBackend

        backend = IsaacBackend(default_description("isaac"), stage=args.stage, headless=not args.gui, physics_hz=args.physics_hz,
                               device=args.device, gain_scale=args.gain_scale, gravity=args.gravity, robot=args.robot)
    elif args.backend == "mock":
        from .server.mock import MockBackend

        backend = MockBackend(default_description("mock"))
    elif args.backend == "anvil":
        from .server.anvil import AnvilBackend

        if not args.devbox:
            print("--devbox <ip> is required for the anvil backend", file=sys.stderr)
            return 2
        backend = AnvilBackend(default_description("anvil"), host=args.devbox, port=args.devbox_port)
    else:
        raise ValueError(args.backend)
    if not args.no_teleop:
        try:
            from .teleop.quest import QuestTeleop

            plugins.append(QuestTeleop(record_root=args.record_root))
        except ImportError as e:
            logging.warning("Quest teleop disabled: %s", e)
    if args.rosbridge_port and args.backend != "anvil":
        try:
            from .ros.rosbridge_server import RosbridgeFacade

            plugins.append(RosbridgeFacade(port=args.rosbridge_port))
        except ImportError as e:
            logging.warning("rosbridge facade disabled: %s", e)
    if args.ros2:
        from .ros.rclpy_bridge import Ros2Bridge

        plugins.append(Ros2Bridge())
    logging.getLogger().setLevel(logging.DEBUG if args.verbose else logging.INFO)  # Kit may lower it
    logging.getLogger("websockets").setLevel(logging.WARNING)
    server = BenchServer(backend, host=args.host, port=args.port, mode=args.mode, plugins=plugins, render_hz=60.0 if args.gui else 0.0)
    try:
        server.run()
    except KeyboardInterrupt:
        server.stop()
    return 0


# ---------------------------------------------------------------------- clients
def _fmt(v) -> str:
    return "[" + ", ".join(f"{x:+.3f}" for x in np.asarray(v).reshape(-1)) + "]"


def cmd_status(args) -> int:
    with _connect(args) as bench:
        st = bench.refresh()
        d = bench.description
        if args.json:
            print(json.dumps({"backend": d.backend, "state": st.to_wire()}, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o)))
            return 0
        print(f"bench   {d.name}  backend={d.backend}  simulated={d.simulated}  t={st.t:.3f}s  {st.extra}")
        for side in ("left", "right"):
            a = st.arm(side)
            print(f"{side:<6}  mode={a.mode:<10} q={_fmt(a.q)} rad")
            print(f"        tcp xyz={_fmt(a.tcp.position)} m rpy={_fmt(np.degrees(a.tcp.rpy))} deg")
            print(f"        gripper {a.gripper.width * 1000:6.1f} mm (target {2 * a.gripper.target * 1000:.1f} mm){'  grasped' if a.gripper.grasped else ''}")
        print("cameras " + ", ".join(f"{c.name} {c.description.width}x{c.description.height}@{c.description.fps:g}" for c in bench.cameras))
    return 0


def cmd_home(args) -> int:
    with _connect(args) as bench:
        r = bench.dehome() if args.dehome else bench.home(path=args.path, speed=args.speed)
        print(json.dumps({k: {"duration": v.get("duration")} for k, v in r.items()}))
    return 0


def cmd_jog(args) -> int:
    with _connect(args) as bench:
        arm = bench.arms[args.arm]
        if args.gripper is not None:
            if args.gripper == "open":
                print(arm.gripper.open())
            elif args.gripper == "close":
                print(arm.gripper.close(torque=args.torque))
            else:
                print(arm.gripper.set_width(float(args.gripper) / 1000.0, torque=args.torque))
        elif args.joint is not None:
            q = arm.q.copy()
            q[args.joint - 1] += args.delta
            print(arm.move_joints(q, speed=args.speed))
        else:
            print(arm.move_by(args.dx, args.dy, args.dz, droll=np.radians(args.droll), dpitch=np.radians(args.dpitch), dyaw=np.radians(args.dyaw), tool=args.tool))
        print(arm)
    return 0


def cmd_snapshot(args) -> int:
    with _connect(args) as bench:
        f = bench.cameras[args.camera].read(depth=args.depth, encoding="png")
        f.save(args.out)
        if args.depth and f.depth is not None:
            np.save(args.out.rsplit(".", 1)[0] + "_depth.npy", f.depth)
        print(f"{args.out}: {f.width}x{f.height} t={f.t:.3f}s K[0,0]={f.K[0, 0]:.1f}")
    return 0


def cmd_record(args) -> int:
    with _connect(args) as bench:
        print(bench.start_recording(args.root, task=args.task, fps=args.fps))
        try:
            time.sleep(args.seconds)
        except KeyboardInterrupt:
            pass
        print(json.dumps(bench.stop_recording(save=True), default=str))
    return 0


def cmd_replay(args) -> int:
    from .policy.replay import load_actions

    actions, fps = load_actions(args.dataset, episode=args.episode)
    with _connect(args) as bench:
        period = 1.0 / (fps * args.speed)
        t0 = time.monotonic()
        for i, a in enumerate(actions):
            bench.act(a)
            delay = t0 + (i + 1) * period - time.monotonic()
            if delay > 0:
                time.sleep(delay)
        print(f"replayed {len(actions)} actions at {fps * args.speed:g} Hz")
    return 0


def cmd_teleop(args) -> int:
    if args.device == "quest":
        print("Quest 3S: open http://<server>:8765/teleop in the Quest Browser (WebXR needs a secure context:\n"
              "  adb reverse tcp:8765 tcp:8765, then http://localhost:8765/teleop), press Enter VR.\n"
              "  Grip = clutch, trigger = gripper, A/B = record start/stop, Y = home.")
        return 0
    with _connect(args) as bench:
        if args.device == "keyboard":
            from .teleop.keyboard import run_keyboard

            run_keyboard(bench)
        else:
            from .teleop.spacemouse import run_spacemouse

            run_spacemouse(bench, arm=args.arm)
    return 0


def cmd_policy(args) -> int:
    from .policy.runner import PolicyRunner

    with _connect(args) as bench:
        runner = PolicyRunner(bench, args.checkpoint, device=args.device, task=args.task, fps=args.fps)
        stats = runner.run(seconds=args.seconds)
        print(json.dumps(stats, default=str))
    return 0


def cmd_specs(args) -> int:
    from . import specs

    return specs.main(["--sync"] if args.sync else ["--check"] if args.check else [])


# ---------------------------------------------------------------------- parser
def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog="yam", description="OpenYAM bench: Isaac Sim twin and real robot, one interface")
    p.add_argument("-v", "--verbose", action="store_true")
    sub = p.add_subparsers(dest="cmd", required=True)

    def client(name, fn, help_):
        sp = sub.add_parser(name, help=help_)
        sp.add_argument("-t", "--target", default=None, help="gpu-box | ssh://host | host:port | mock:// | anvil://<devbox-ip>")
        sp.set_defaults(fn=fn)
        return sp

    s = sub.add_parser("serve", help="run a bench server")
    s.add_argument("--backend", choices=["isaac", "mock", "anvil"], default="isaac")
    s.add_argument("--host", default="0.0.0.0")
    s.add_argument("--port", type=int, default=8765)
    s.add_argument("--mode", choices=["realtime", "fast", "paused"], default="realtime")
    s.add_argument("--stage", default=None, help="USD stage (default scenes/bench/openyam_bench.usda)")
    s.add_argument("--robot", choices=["auto", "openyam", "standin"], default="auto")
    s.add_argument("--physics-hz", type=float, default=240.0)
    s.add_argument("--device", default="cpu", help="PhysX device: cpu (fast for 2 arms) or cuda:0 (needed for particle fluids)")
    s.add_argument("--gain-scale", type=float, default=1.0, help="multiply Anvil's teleop kp/kd")
    s.add_argument("--gravity", choices=["ff", "off", "none"], default="ff",
                   help="ff: real gravity + computed feed-forward (default); off: no gravity on arm links; none: no compensation")
    s.add_argument("--gui", action="store_true", help="open the Isaac window (needs a display)")
    s.add_argument("--rosbridge-port", type=int, default=9090, help="rosbridge facade mirroring Anvil topics (0 = off)")
    s.add_argument("--ros2", action="store_true", help="also mirror Anvil topics on DDS via rclpy")
    s.add_argument("--no-teleop", action="store_true")
    s.add_argument("--record-root", default=None, help="where Quest A/B buttons record episodes")
    s.add_argument("--devbox", default=None, help="anvil backend: Devbox host")
    s.add_argument("--devbox-port", type=int, default=9090)
    s.set_defaults(fn=cmd_serve)

    st = client("status", cmd_status, "print arm, gripper and sim state")
    st.add_argument("--json", action="store_true")
    h = client("home", cmd_home, "move to Anvil's ready pose")
    h.add_argument("--path", action="store_true", help="follow Anvil's homing waypoints")
    h.add_argument("--dehome", action="store_true", help="homing path backwards to zero")
    h.add_argument("--speed", type=float, default=None)
    j = client("jog", cmd_jog, "small relative moves")
    j.add_argument("--arm", choices=["left", "right"], default="left")
    for k in ("dx", "dy", "dz"):
        j.add_argument(f"--{k}", type=float, default=0.0, help="m")
    for k in ("droll", "dpitch", "dyaw"):
        j.add_argument(f"--{k}", type=float, default=0.0, help="deg")
    j.add_argument("--tool", action="store_true", help="tool axes instead of world axes")
    j.add_argument("--joint", type=int, default=None)
    j.add_argument("--delta", type=float, default=0.0, help="rad, with --joint")
    j.add_argument("--speed", type=float, default=None)
    j.add_argument("--gripper", default=None, help="open | close | <width mm>")
    j.add_argument("--torque", type=float, default=None, help="gripper N*m")
    sn = client("snapshot", cmd_snapshot, "save one camera frame")
    sn.add_argument("--camera", default="top")
    sn.add_argument("--depth", action="store_true")
    sn.add_argument("out")
    r = client("record", cmd_record, "record a LeRobot v3 episode on the server")
    r.add_argument("root")
    r.add_argument("--task", default="manipulation")
    r.add_argument("--fps", type=float, default=None)
    r.add_argument("--seconds", type=float, default=10.0)
    rp = client("replay", cmd_replay, "replay a dataset episode's actions")
    rp.add_argument("dataset")
    rp.add_argument("--episode", type=int, default=0)
    rp.add_argument("--speed", type=float, default=1.0)
    tp = client("teleop", cmd_teleop, "keyboard / spacemouse / quest teleop")
    tp.add_argument("device", choices=["keyboard", "spacemouse", "quest"])
    tp.add_argument("--arm", choices=["left", "right"], default="left")
    po = client("policy", cmd_policy, "run a LeRobot policy (ACT, Diffusion, SmolVLA, Pi0, Pi0.5)")
    po.add_argument("checkpoint")
    po.add_argument("--task", default=None)
    po.add_argument("--fps", type=float, default=30.0)
    po.add_argument("--seconds", type=float, default=30.0)
    po.add_argument("--device", default="cuda")
    sp_ = sub.add_parser("specs", help="show the bench geometry/gains the SDK derives from specs + URDFs")
    g_ = sp_.add_mutually_exclusive_group()
    g_.add_argument("--sync", action="store_true", help="rewrite the bundled snapshot from the repo checkout")
    g_.add_argument("--check", action="store_true", help="exit 1 if the bundled snapshot is stale")
    sp_.set_defaults(fn=cmd_specs)
    return p


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    logging.basicConfig(level=logging.DEBUG if args.verbose else logging.INFO, format="%(asctime)s %(name)s %(levelname)s %(message)s")
    logging.getLogger("websockets").setLevel(logging.WARNING)
    try:
        return int(args.fn(args) or 0)
    except KeyboardInterrupt:
        return 130


if __name__ == "__main__":
    sys.exit(main())
