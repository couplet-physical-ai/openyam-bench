"""Move/hold/gripper/camera measurements of a running bench server through the SDK.

    python tools/measure.py [target]          # default ws://127.0.0.1:8766 (the test port)

Prints one JSON object. Uses only the public client, so the same script measures the twin
and (with ``anvil://<devbox>``) the real robot. It moves both arms; do not point it at a
server someone else is using.
"""

from __future__ import annotations

import json
import sys
import time

import numpy as np

import openyam_bench as yam


def _settle(bench, s: float) -> None:
    t0 = bench.sim.time if bench.simulated else time.monotonic()
    while (bench.sim.time if bench.simulated else time.monotonic()) - t0 < s:
        time.sleep(0.02)


def main() -> int:
    target = sys.argv[1] if len(sys.argv) > 1 else "ws://127.0.0.1:8766"
    out: dict = {"target": target}
    with yam.connect(target) as bench:
        d = bench.description
        out["backend"] = bench.backend
        out["sources"] = d.sources
        out["bases"] = {s: [round(v, 5) for v in d.arms[s].base_pose[:3]] for s in d.arms}
        out["stage_from_world"] = [round(v, 4) for v in (d.stage_from_world or [])[:3]]
        bench.home()
        _settle(bench, 1.0)
        st = bench.refresh()
        out["home_err_rad"] = {s: float(np.abs(getattr(st, s).q - np.asarray(d.arms[s].home)).max()) for s in ("left", "right")}
        q2 = np.array([0.3, 1.0, 0.8, -0.3, 0.4, 0.5])
        bench.left.move_joints(q2, duration=2.0)
        bench.right.move_joints(q2 * [-1, 1, 1, 1, -1, -1], duration=2.0)
        _settle(bench, 3.0)
        st = bench.refresh()
        out["hold_err_rad_3s"] = {"left": float(np.abs(st.left.q - q2).max()), "right": float(np.abs(st.right.q - q2 * [-1, 1, 1, 1, -1, -1]).max())}
        bench.home()
        _settle(bench, 1.0)
        start = bench.left.tcp
        goal = start.translated(0.05, 0.0, 0.0)
        bench.left.move_to(goal, linear=True)
        _settle(bench, 0.3)
        dp, dr = bench.refresh().left.tcp.distance(goal)
        out["move_to_5cm_linear_err_after_0.3s"] = {"mm": round(dp * 1e3, 2), "deg": round(float(np.degrees(dr)), 3)}
        _settle(bench, 1.0)
        dp, dr = bench.refresh().left.tcp.distance(goal)
        out["move_to_5cm_linear_err_after_1.3s"] = {"mm": round(dp * 1e3, 2), "deg": round(float(np.degrees(dr)), 3)}
        t0 = bench.sim.time
        r = bench.right.gripper.close()
        out["gripper_close"] = {**{k: (round(v, 5) if isinstance(v, float) else v) for k, v in r.items()}, "sim_s": round(bench.sim.time - t0, 3),
                                "effort_Nm": round(bench.refresh().right.gripper.effort, 3)}
        t0 = bench.sim.time
        r = bench.right.gripper.open()
        out["gripper_open"] = {**{k: (round(v, 5) if isinstance(v, float) else v) for k, v in r.items()}, "sim_s": round(bench.sim.time - t0, 3)}
        for cam in bench.cameras.names:
            f = bench.cameras[cam].read(depth=True)
            out.setdefault("cameras", {})[cam] = {"shape": list(f.rgb.shape), "mean": round(float(f.rgb.mean()), 1),
                                                  "depth_median_m": round(float(np.nanmedian(f.depth)), 3) if f.depth is not None else None,
                                                  "pose": [round(v, 4) for v in f.pose.to_list()[:3]]}
        t_sim, t_wall = bench.sim.time, time.monotonic()
        time.sleep(5.0)
        out["realtime_factor_5s"] = round((bench.sim.time - t_sim) / (time.monotonic() - t_wall), 3)
        bench.home()
    print(json.dumps(out, indent=1))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
