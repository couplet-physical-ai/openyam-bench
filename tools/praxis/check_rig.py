"""Cross-check our arm kinematics against the Praxis YAM rig (MuJoCo Menagerie i2rt_yam).

For random joint configurations, compares the Praxis ``grasp_site`` pose (praxis_sim, rig frame)
with what ``openyam_bench.policies.praxis.rig`` computes from our URDF's ``hand_tcp``: joint
zeros/axes must agree, the tool frames must differ by R_TOOL = Rz(+90 deg), and the positions
by the gripper difference only.

    uv pip install -e <praxis-1-oss>/packages/praxis-sim scipy
    python tools/praxis/check_rig.py [--urdf assets/openyam/urdf/openyam.urdf]
"""

from __future__ import annotations

import argparse
import json

import numpy as np


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--urdf", default=None, help="arm URDF (default: the one default_description finds)")
    ap.add_argument("--n", type=int, default=50)
    args = ap.parse_args()

    import mujoco
    from praxis_sim import yam_scene as ys

    from openyam_bench.description import default_description
    from openyam_bench.policies.praxis.policy import _flange_chain
    from openyam_bench.policies.praxis.rig import RigFrame

    d = default_description(urdf=args.urdf)
    frame = RigFrame.from_description(d)
    m = ys.build_model(ys.YamSceneConfig())
    data = mujoco.MjData(m)
    rng = np.random.default_rng(0)
    out = {}
    for side in ("left", "right"):
        ch = _flange_chain(d.arms[side])
        base = d.arms[side].base.matrix
        dp, dr = [], []
        for _ in range(args.n):
            q = rng.uniform(-1, 1, 6) * [1.5, 1.2, 1.2, 1.0, 1.0, 1.5] + [0, 1.2, 0.6, 0.5, 0, 0]
            for i, v in enumerate(q):
                data.qpos[m.jnt_qposadr[m.joint(f"{side}/joint{i + 1}").id]] = v
            mujoco.mj_forward(m, data)
            s = m.site(f"{side}/grasp_site").id
            p_mj, R_mj = data.site_xpos[s].copy(), data.site_xmat[s].reshape(3, 3)
            T = frame.grasp_from_flange(base @ ch.fk_matrix(q), side)
            dp.append(np.linalg.norm(T[:3, 3] - p_mj))
            c = np.clip((np.trace(T[:3, :3].T @ R_mj) - 1) / 2, -1, 1)
            dr.append(np.degrees(np.arccos(c)))
        out[side] = {"pos_err_mm_mean": 1000 * float(np.mean(dp)), "pos_err_mm_max": 1000 * float(np.max(dp)),
                     "rot_err_deg_mean": float(np.mean(dr)), "rot_err_deg_max": float(np.max(dr)),
                     "base": d.arms[side].base.to_list()}
    out["urdf"] = d.sources.get("urdf")
    print(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
