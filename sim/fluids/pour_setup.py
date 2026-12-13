"""Shared scene layout for the pour: studio table, glass tumbler, glass pitcher with 0.5 L of PBD water.

Used by the bake (physics) and by the renderer (which rebuilds the identical static scene and then plays
back the baked cache), so both always agree on geometry and materials.
"""
from __future__ import annotations

import os

import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom

from . import geom
from . import usdbuild as ub

# World layout (table top at z = 0 for the studio proof; the bench stage supplies its own table height)
CUP_POS = (0.0, 0.0, 0.0005)
PITCHER_HOME = (-0.170, 0.0, 0.0005)       # pitcher base on the table, spout towards +X (the cup)
WATER_L = 0.5                              # litres in the pitcher at the start

PATHS = dict(
    scene="/World/physicsScene",
    cup="/World/Pour/cup",
    pitcher="/World/Pour/pitcher",
    fluid="/World/Pour/water_system",
    particles="/World/Pour/water_particles",
    water_mesh="/World/Pour/water_surface",
    balls="/World/Pour/balls",
    looks="/World/Looks",
)


def build(stage, hdri=None, render_only=False, pitcher_kinematic=True, table_top_z=0.0, studio=True,
          cup_pos=CUP_POS, pitcher_pos=PITCHER_HOME, pitcher_quat=(1, 0, 0, 0), cup_quat=(1, 0, 0, 0),
          scene_path=None, fill_ml=None, liquid_look="water", balls=None):
    """balls = dict(n, d, rho): a pitcher of rigid steel balls instead of liquid."""
    ub.new_stage(stage)
    if not render_only and scene_path is None:
        ub.physics_scene(stage, PATHS["scene"], hz=480)
    scene_path = scene_path or PATHS["scene"]
    L = PATHS["looks"]
    glass = ub.glass_material(stage, L + "/glass")
    water = ub.water_material(stage, L + "/water", liquid_look)
    gphys = ub.physics_material(stage, L + "/glass_phys", 0.7, 0.6, 0.0)
    if studio:
        ub.add_studio(stage, table_top_z=table_top_z, hdri=hdri)
    UsdGeom.Xform.Define(stage, "/World/Pour")
    cup, cinfo = ub.add_cup(stage, PATHS["cup"], cup_pos, cup_quat, glass_mat=str(glass.GetPath()),
                            phys_mat=str(gphys.GetPath()))
    pit, pinfo = ub.add_pitcher(stage, PATHS["pitcher"], pitcher_pos, pitcher_quat, kinematic=pitcher_kinematic,
                                glass_mat=str(glass.GetPath()), phys_mat=str(gphys.GetPath()))
    info = dict(cup=cinfo, pitcher=pinfo)
    if render_only:
        m = UsdGeom.Mesh.Define(stage, PATHS["water_mesh"])
        m.CreateSubdivisionSchemeAttr("none")
        ub.bind_render_material(m.GetPrim(), str(water.GetPath()))
        return info
    vs, _ = geom.pitcher_spec()
    R = np.array([ub.quat_rotate(pitcher_quat, e) for e in np.eye(3)]).T
    if balls:
        d, n = float(balls["d"]), int(balls["n"])
        lat = d * 1.06
        local = ub.sample_vessel_fill(vs, n * lat ** 3, lat, margin=0.5 * d + 0.0008)
        assert len(local) >= n, f"pitcher holds only {len(local)} balls of {d} m in the lattice"
        world = local[:n] @ R.T + np.asarray(pitcher_pos)[None]
        m_ball = float(balls["rho"]) * math.pi / 6.0 * d ** 3
        steel = ub.steel_material(stage, L + "/steel")
        mu = float(balls.get("mu", 0.15))
        sphys = ub.physics_material(stage, L + "/steel_phys", mu, mu, 0.25)
        ub.add_balls(stage, PATHS["balls"], world, 0.5 * d, m_ball, phys_mat=str(sphys.GetPath()),
                     render_mat=str(steel.GetPath()), ccd=bool(balls.get("ccd", False)))
        info.update(n_balls=n, ball_d=d, ball_mass=m_ball, balls_mass=m_ball * n)
        return info
    ub.add_water_system(stage, PATHS["fluid"], scene_path, render_mat=str(water.GetPath()))
    sp = ub.fluid_spacing()
    vol_l = (fill_ml if fill_ml is not None else WATER_L * 1000.0) * 1e-3
    local = ub.sample_vessel_fill(vs, vol_l * 1e-3, sp, margin=0.0025)
    world = local @ R.T + np.asarray(pitcher_pos)[None]
    ub.add_water_particles(stage, PATHS["particles"], PATHS["fluid"], world, sp)
    info.update(n_particles=int(len(world)), spacing=sp,
                water_mass=float(ub.WATER["rho_phys"] * sp ** 3 * len(world)), liquid_ml=float(len(world) * sp ** 3 * 1e6))
    return info


def iso_mesh(stage):
    """Current PhysX isosurface mesh (points (N,3) f32, tri indices (M,3) i32) or (None, None)."""
    p = stage.GetPrimAtPath(PATHS["fluid"] + "/Isosurface")
    if not p:
        return None, None
    m = UsdGeom.Mesh(p)
    v = m.GetPointsAttr().Get()
    i = m.GetFaceVertexIndicesAttr().Get()
    if v is None or i is None or len(v) == 0:
        return np.zeros((0, 3), np.float32), np.zeros((0, 3), np.int32)
    return np.asarray(v, np.float32), np.asarray(i, np.int32).reshape(-1, 3)


def particles(stage):
    pts = UsdGeom.Points(stage.GetPrimAtPath(PATHS["particles"]))
    return np.asarray(pts.GetPointsAttr().Get(), np.float32)


def world_pose(stage, path):
    xf = UsdGeom.Xformable(stage.GetPrimAtPath(path))
    m = xf.ComputeLocalToWorldTransform(0)
    t = m.ExtractTranslation()
    q = m.ExtractRotation().GetQuat()
    return [t[0], t[1], t[2]], [q.GetReal(), *q.GetImaginary()]


def fluid_in_vessel(stage, vessel="cup", particles_path=None, vessel_path=None):
    """Stable hook for openyam_bench `world.fluid(name)`: water currently inside a vessel.

    vessel: "cup" (tumbler) or "pitcher". Returns {"n": particles, "ml": millilitres, "total_ml": all water}.
    """
    from . import usdbuild as _ub
    P = np.asarray(UsdGeom.Points(stage.GetPrimAtPath(particles_path or PATHS["particles"])).GetPointsAttr().Get(),
                   np.float32)
    pos, q = world_pose(stage, vessel_path or PATHS[vessel])
    spec = geom.cup_spec() if vessel == "cup" else geom.pitcher_spec()[0]
    n = count_in_vessel(P, pos, q, spec)
    ml = _ub.fluid_spacing() ** 3 * 1e6
    return dict(n=n, ml=n * ml, total_ml=len(P) * ml)


def count_in_vessel(P, pos, quat, spec):
    R = np.array([ub.quat_rotate(quat, e) for e in np.eye(3)]).T
    L = (P - np.asarray(pos)[None]) @ R
    r = np.hypot(L[:, 0], L[:, 1])
    return int(((L[:, 2] > spec.base - 0.002) & (L[:, 2] < spec.height + 0.002)
                & (r < spec.r_in(np.clip(L[:, 2], 0, spec.height)) + 0.001)).sum())


def count_in_cup(P, cup_pos, cup_quat=(1, 0, 0, 0)):
    """Particles inside the tumbler's inner volume (in the cup frame)."""
    cs = geom.cup_spec()
    R = np.array([ub.quat_rotate(cup_quat, e) for e in np.eye(3)]).T
    L = (P - np.asarray(cup_pos)[None]) @ R
    r = np.hypot(L[:, 0], L[:, 1])
    return int(((L[:, 2] > cs.base - 0.002) & (L[:, 2] < cs.height + 0.002) & (r < cs.r_in(L[:, 2]) + 0.001)).sum())
