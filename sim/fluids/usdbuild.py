"""USD/PhysX builders for the pour scene (run inside Isaac Sim 6.1/6.2 python).

Conventions (CONTRACT.md): Z up, metres, kilograms.
"""
from __future__ import annotations

import math
import os

import numpy as np
from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade, Vt

from . import geom

HERE = os.path.dirname(os.path.abspath(__file__))

# ------------------------------------------------------------------------------------------ water
# PhysX PBD water. Spacing 2.97 mm  -> ~19k particles per 0.5 L.
WATER = dict(
    particle_contact_offset=0.0025,   # m; fluid rest offset = 0.594 * this, spacing = 2 * that
    solver_iterations=16,
    max_velocity=4.0,                 # m/s clamp, keeps contacts robust at 480 Hz
    viscosity=0.0091,                 # PBD (dimensionless) - low: water
    cohesion=0.01,
    surface_tension=0.0074,
    friction=0.1,
    adhesion=0.0,
    damping=0.0,
    vorticity=0.5,
    density=1000.0,                   # kg/m^3, water (PBD material + bookkeeping: 1 particle = spacing^3 of water)
    # PhysX derives the particle mass from MassAPI density x its own per-particle volume. An explicit MassAPI mass
    # transmits only ~8% of the water's weight to the glass (spring-scale test, sim/fluids/test_coupling.py), so we
    # use density mode, calibrated so 0.5 L resting in the pitcher weighs 0.50 kg on the scale (413 -> 0.518 kg).
    mass_density=400.0,
    rho_phys=1000.0,                  # kg/m^3 the liquid really has; MassAPI density = mass_density * rho_phys / 1000
    api_density=None,                 # explicit MassAPI density (spring-scale calibrated per liquid), overrides the above
    smoothing=0.8,
    aniso_scale=3.0, aniso_min=0.2, aniso_max=1.5,
    iso_grid=0.0018, iso_surface_distance=0.0016, iso_smoothing_radius=0.0036,
    iso_mesh_smoothing=4, iso_normal_smoothing=4, iso_max_subgrids=16384,
)


def fluid_spacing(pco: float | None = None) -> float:
    pco = WATER["particle_contact_offset"] if pco is None else pco
    return 2.0 * 0.99 * 0.6 * pco


# ------------------------------------------------------------------------------------------ stage
def new_stage(stage):
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
    world = UsdGeom.Xform.Define(stage, "/World")
    stage.SetDefaultPrim(world.GetPrim())
    return world


def physics_scene(stage, path="/World/physicsScene", hz=480):
    scene = UsdPhysics.Scene.Define(stage, path)
    scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
    scene.CreateGravityMagnitudeAttr(9.81)
    ps = PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim())
    ps.CreateEnableGPUDynamicsAttr(True)       # particles need GPU dynamics
    ps.CreateBroadphaseTypeAttr("GPU")
    ps.CreateSolverTypeAttr("TGS")
    ps.CreateTimeStepsPerSecondAttr(hz)
    ps.CreateEnableCCDAttr(True)
    ps.CreateEnableStabilizationAttr(False)
    ps.CreateGpuMaxParticleContactsAttr(4 * 1024 * 1024)
    ps.CreateGpuMaxRigidContactCountAttr(1024 * 1024)
    ps.CreateGpuMaxRigidPatchCountAttr(256 * 1024)
    ps.CreateGpuFoundLostPairsCapacityAttr(1024 * 1024)
    ps.CreateGpuFoundLostAggregatePairsCapacityAttr(1024 * 1024)
    ps.CreateGpuTotalAggregatePairsCapacityAttr(1024 * 1024)
    ps.CreateGpuCollisionStackSizeAttr(256 * 1024 * 1024)
    ps.CreateGpuHeapCapacityAttr(256 * 1024 * 1024)
    ps.CreateGpuTempBufferCapacityAttr(64 * 1024 * 1024)
    return scene


def physics_material(stage, path, static_friction, dynamic_friction, restitution=0.0, density=None):
    mat = UsdShade.Material.Define(stage, path)
    api = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
    api.CreateStaticFrictionAttr(static_friction)
    api.CreateDynamicFrictionAttr(dynamic_friction)
    api.CreateRestitutionAttr(restitution)
    if density is not None:
        api.CreateDensityAttr(density)
    px = PhysxSchema.PhysxMaterialAPI.Apply(mat.GetPrim())
    px.CreateFrictionCombineModeAttr("max")
    px.CreateRestitutionCombineModeAttr("min")
    return mat


def bind_physics_material(prim, mat_path):
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(
        UsdShade.Material.Get(prim.GetStage(), mat_path), UsdShade.Tokens.weakerThanDescendants, "physics")


# ------------------------------------------------------------------------------------------ render materials
def mdl_material(stage, path, mdl, sub, inputs: dict):
    mat = UsdShade.Material.Define(stage, path)
    sh = UsdShade.Shader.Define(stage, path + "/Shader")
    sh.CreateImplementationSourceAttr(UsdShade.Tokens.sourceAsset)
    sh.SetSourceAsset(Sdf.AssetPath(mdl), "mdl")
    sh.SetSourceAssetSubIdentifier(sub, "mdl")
    for k, v in inputs.items():
        if isinstance(v, bool):
            sh.CreateInput(k, Sdf.ValueTypeNames.Bool).Set(v)
        elif isinstance(v, (tuple, list)) and len(v) == 3:
            sh.CreateInput(k, Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*v))
        elif isinstance(v, (tuple, list)) and len(v) == 2:
            sh.CreateInput(k, Sdf.ValueTypeNames.Float2).Set(Gf.Vec2f(*v))
        elif isinstance(v, str):
            sh.CreateInput(k, Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(v))
        elif isinstance(v, int) and not isinstance(v, bool):
            sh.CreateInput(k, Sdf.ValueTypeNames.Int).Set(v)
        else:
            sh.CreateInput(k, Sdf.ValueTypeNames.Float).Set(float(v))
    out = sh.CreateOutput("out", Sdf.ValueTypeNames.Token)
    mat.CreateSurfaceOutput("mdl").ConnectToSource(out)
    mat.CreateVolumeOutput("mdl").ConnectToSource(out)
    mat.CreateDisplacementOutput("mdl").ConnectToSource(out)
    return mat


def glass_material(stage, path, ior=1.52, color=(0.97, 0.99, 0.985), depth=0.03, rough=0.0):
    return mdl_material(stage, path, "OmniGlass.mdl", "OmniGlass", dict(
        glass_ior=ior, glass_color=color, depth=depth, frosting_roughness=rough, thin_walled=False))


# liquid looks (render only). Transmission colour is reached after `depth` metres of liquid.
LIQUID_LOOKS = {
    "water": dict(kind="glass", ior=1.333, color=(0.82, 0.93, 0.975), depth=0.15),
    # dyed water: deep but transparent blue, reads through the glass at any distance
    "blue": dict(kind="glass", ior=1.333, color=(0.10, 0.42, 0.95), depth=0.02),
    # orange juice-like amber (clear, not pulpy)
    "amber": dict(kind="glass", ior=1.34, color=(0.98, 0.42, 0.04), depth=0.02),
    # liquid metal: mirror, slightly blue-grey, very low roughness
    # mercury: opaque liquid metal, no transmission; neutral silver base 0.78, near-mirror
    "mercury": dict(kind="metal", color=(0.78, 0.78, 0.78), rough=0.03),
}


def water_material(stage, path, look="water"):
    L = LIQUID_LOOKS[look]
    if L["kind"] == "metal":
        return pbr_material(stage, path, L["color"], rough=L["rough"], metal=1.0, specular_level=0.5)
    return mdl_material(stage, path, "OmniGlass.mdl", "OmniGlass", dict(
        glass_ior=L["ior"], glass_color=L["color"], depth=L["depth"], frosting_roughness=0.0, thin_walled=False))


def steel_material(stage, path):
    """Polished chrome steel (bearing balls)."""
    return pbr_material(stage, path, (0.78, 0.79, 0.80), rough=0.06, metal=1.0, specular_level=0.5)


def add_balls(stage, root, centers_world, radius, mass, phys_mat=None, render_mat=None, ccd=True):
    """Rigid steel balls: one rigid body each (sphere collider), real mass, PhysX GPU contacts."""
    UsdGeom.Scope.Define(stage, root)
    paths = []
    for i, c in enumerate(np.asarray(centers_world, float)):
        sp = UsdGeom.Sphere.Define(stage, f"{root}/b_{i:04d}")
        sp.CreateRadiusAttr(float(radius))
        r = float(radius)
        sp.CreateExtentAttr([Gf.Vec3f(-r, -r, -r), Gf.Vec3f(r, r, r)])   # unauthored extent = +-1 m -> all-pairs
        sp.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Vec3d(*c.tolist()))
        sp.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Quatd(1, 0, 0, 0))
        prim = sp.GetPrim()
        UsdPhysics.CollisionAPI.Apply(prim)
        UsdPhysics.RigidBodyAPI.Apply(prim)
        UsdPhysics.MassAPI.Apply(prim).CreateMassAttr(float(mass))
        rb = PhysxSchema.PhysxRigidBodyAPI.Apply(prim)
        rb.CreateEnableCCDAttr(bool(ccd))
        rb.CreateSolverPositionIterationCountAttr(16)
        rb.CreateSolverVelocityIterationCountAttr(2)
        rb.CreateSleepThresholdAttr(0.0)
        rb.CreateMaxDepenetrationVelocityAttr(1.0)
        collision_offsets(prim, 0.0015, 0.0)
        if phys_mat:
            bind_physics_material(prim, phys_mat)
        if render_mat:
            bind_render_material(prim, render_mat)
        paths.append(str(prim.GetPath()))
    return paths


def pbr_material(stage, path, color, rough=0.5, metal=0.0, **extra):
    d = dict(diffuse_color_constant=tuple(color), reflection_roughness_constant=rough, metallic_constant=metal)
    d.update(extra)
    return mdl_material(stage, path, "OmniPBR.mdl", "OmniPBR", d)


def bind_render_material(prim, mat_path):
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(UsdShade.Material.Get(prim.GetStage(), mat_path),
                                                 UsdShade.Tokens.strongerThanDescendants)


# ------------------------------------------------------------------------------------------ geometry
def add_mesh(stage, path, V, F, normals=True, subdiv="none"):
    m = UsdGeom.Mesh.Define(stage, path)
    m.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(np.asarray(V, np.float32)))
    m.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(F), 3, np.int32)))
    m.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(np.asarray(F, np.int32).reshape(-1)))
    m.CreateSubdivisionSchemeAttr(subdiv)
    if normals:
        n = geom.vertex_normals(np.asarray(V, float), np.asarray(F))
        m.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(n.astype(np.float32)))
        m.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
    lo, hi = np.asarray(V).min(0), np.asarray(V).max(0)
    m.CreateExtentAttr([Gf.Vec3f(*lo.tolist()), Gf.Vec3f(*hi.tolist())])
    return m


def add_box(stage, path, center, half, collide=True, visible=True, quat=None):
    cu = UsdGeom.Cube.Define(stage, path)
    cu.CreateSizeAttr(2.0)
    x = UsdGeom.XformCommonAPI(cu)
    cu.AddTranslateOp().Set(Gf.Vec3d(*center))
    if quat is not None:
        cu.AddOrientOp().Set(Gf.Quatf(*quat))
    cu.AddScaleOp().Set(Gf.Vec3f(*half))
    if collide:
        UsdPhysics.CollisionAPI.Apply(cu.GetPrim())
    if not visible:
        cu.CreateVisibilityAttr("invisible")
    return cu


def set_pose(xf: UsdGeom.Xformable, pos, quat_wxyz):
    """Author translate + orient ops (creates them once)."""
    ops = {op.GetOpName(): op for op in xf.GetOrderedXformOps()}
    t = ops.get("xformOp:translate") or xf.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble)
    o = ops.get("xformOp:orient") or xf.AddOrientOp(UsdGeom.XformOp.PrecisionDouble)
    t.Set(Gf.Vec3d(*map(float, pos)))
    o.Set(Gf.Quatd(*map(float, quat_wxyz)))


def collision_offsets(prim, contact=0.004, rest=0.0):
    pc = PhysxSchema.PhysxCollisionAPI.Apply(prim)
    pc.CreateContactOffsetAttr(contact)
    pc.CreateRestOffsetAttr(rest)


def sdf_collider(prim, resolution=320):
    UsdPhysics.CollisionAPI.Apply(prim)
    mc = UsdPhysics.MeshCollisionAPI.Apply(prim)
    mc.CreateApproximationAttr("sdf")
    sdf = PhysxSchema.PhysxSDFMeshCollisionAPI.Apply(prim)
    sdf.CreateSdfResolutionAttr(resolution)
    sdf.CreateSdfSubgridResolutionAttr(6)
    sdf.CreateSdfNarrowBandThicknessAttr(0.01)
    sdf.CreateSdfMarginAttr(0.002)
    collision_offsets(prim)


# ------------------------------------------------------------------------------------------ vessels
def _rigid(prim, mass, com, inertia, kinematic=False):
    rb = UsdPhysics.RigidBodyAPI.Apply(prim)
    rb.CreateKinematicEnabledAttr(bool(kinematic))
    prb = PhysxSchema.PhysxRigidBodyAPI.Apply(prim)
    prb.CreateSolverPositionIterationCountAttr(32)
    prb.CreateSolverVelocityIterationCountAttr(4)
    prb.CreateEnableCCDAttr(True)
    prb.CreateMaxDepenetrationVelocityAttr(1.0)
    prb.CreateSleepThresholdAttr(0.0)
    mapi = UsdPhysics.MassAPI.Apply(prim)
    mapi.CreateMassAttr(float(mass))
    mapi.CreateCenterOfMassAttr(Gf.Vec3f(*map(float, com)))
    w, R = np.linalg.eigh(inertia)
    if np.linalg.det(R) < 0:
        R[:, 0] *= -1
    q = Gf.Matrix3d(*R.T.reshape(-1).tolist()).ExtractRotation().GetQuat()
    mapi.CreateDiagonalInertiaAttr(Gf.Vec3f(*map(float, w)))
    mapi.CreatePrincipalAxesAttr(Gf.Quatf(float(q.GetReal()), *map(float, q.GetImaginary())))


def add_pitcher(stage, path, pos, quat=(1, 0, 0, 0), kinematic=False, glass_mat=None, phys_mat=None,
                glass_density=2500.0):
    """Glass jug: SDF body collider (exact visual mesh) + 3 box colliders on the handle."""
    vs, hs = geom.pitcher_spec()
    xf = UsdGeom.Xform.Define(stage, path)
    set_pose(xf, pos, quat)
    V, F = geom.lathe(vs)
    HV, HF = geom.sweep_handle(vs, hs)
    body = add_mesh(stage, path + "/body", V, F)
    handle = add_mesh(stage, path + "/handle", HV, HF)
    sdf_collider(body.GetPrim(), resolution=384)
    for i, (c, h) in enumerate(geom.handle_boxes(vs, hs)):
        b = add_box(stage, f"{path}/handle_col{i}", c, h, collide=True, visible=False)
        b.CreatePurposeAttr("guide")
        collision_offsets(b.GetPrim(), 0.002, 0.0)
    m1, c1, I1, _ = geom.mass_properties(V, F, glass_density)
    m2, c2, I2, _ = geom.mass_properties(HV, HF, glass_density)
    m = m1 + m2
    com = (m1 * c1 + m2 * c2) / m
    def shift(I, mi, ci):
        d = ci - com
        return I + mi * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
    I = shift(I1, m1, c1) + shift(I2, m2, c2)
    _rigid(xf.GetPrim(), m, com, I, kinematic)
    if glass_mat:
        for p in (body, handle):
            bind_render_material(p.GetPrim(), glass_mat)
    if phys_mat:
        bind_physics_material(xf.GetPrim(), phys_mat)
    info = dict(mass=m, com=com.tolist(), spout_tip=[vs.r_top + vs.spout_depth, 0.0, vs.height - vs.spout_drop],
                handle_bar=geom.handle_boxes(vs, hs)[0])
    xf.GetPrim().SetCustomDataByKey("yam_pour", {"mass_kg": float(m)})
    return xf, info


def add_cup(stage, path, pos, quat=(1, 0, 0, 0), kinematic=False, glass_mat=None, phys_mat=None,
            glass_density=2500.0):
    cs = geom.cup_spec()
    xf = UsdGeom.Xform.Define(stage, path)
    set_pose(xf, pos, quat)
    V, F = geom.lathe(cs)
    body = add_mesh(stage, path + "/body", V, F)
    sdf_collider(body.GetPrim(), resolution=320)
    m, com, I, _ = geom.mass_properties(V, F, glass_density)
    _rigid(xf.GetPrim(), m, com, I, kinematic)
    if glass_mat:
        bind_render_material(body.GetPrim(), glass_mat)
    if phys_mat:
        bind_physics_material(xf.GetPrim(), phys_mat)
    return xf, dict(mass=m, com=com.tolist())


# ------------------------------------------------------------------------------------------ water
def add_water_system(stage, path, scene_path, render_mat=None):
    W = WATER
    psys = PhysxSchema.PhysxParticleSystem.Define(stage, path)
    psys.CreateSimulationOwnerRel().SetTargets([Sdf.Path(scene_path)])
    psys.CreateParticleContactOffsetAttr(W["particle_contact_offset"])
    psys.CreateSolverPositionIterationCountAttr(W["solver_iterations"])
    psys.CreateMaxVelocityAttr(W["max_velocity"])
    psys.CreateEnableCCDAttr(True)
    from omni.physx.scripts import particleUtils, physicsUtils
    particleUtils.add_physx_particle_smoothing(stage, psys.GetPath(), strength=W["smoothing"])
    particleUtils.add_physx_particle_anisotropy(stage, psys.GetPath(), scale=W["aniso_scale"],
                                                min=W["aniso_min"], max=W["aniso_max"])
    particleUtils.add_physx_particle_isosurface(
        stage, psys.GetPath(), grid_spacing=W["iso_grid"], surface_distance=W["iso_surface_distance"],
        grid_smoothing_radius=W["iso_smoothing_radius"], num_mesh_smoothing_passes=W["iso_mesh_smoothing"],
        num_mesh_normal_smoothing_passes=W["iso_normal_smoothing"], max_subgrids=W["iso_max_subgrids"])
    mat_path = path + "/water_pbd"
    particleUtils.add_pbd_particle_material(
        stage, mat_path, viscosity=W["viscosity"], cohesion=W["cohesion"], surface_tension=W["surface_tension"],
        friction=W["friction"], damping=W["damping"], adhesion=W["adhesion"],
        vorticity_confinement=W["vorticity"], density=W["density"])
    physicsUtils.add_physics_material_to_prim(stage, psys.GetPrim(), mat_path)
    if render_mat:
        # the isosurface mesh uses the render material bound to the particle system
        bind_render_material(psys.GetPrim(), render_mat)
    return psys


def sample_vessel_fill(spec: geom.VesselSpec, volume_m3: float, spacing: float, margin: float, seed=0):
    """Lattice points inside the vessel's inner volume, filled bottom-up to `volume_m3` of water.

    Each particle represents spacing^3 of water (the PBD rest density), so N = V / spacing^3.
    """
    rng = np.random.default_rng(seed)
    n_target = int(round(volume_m3 / spacing ** 3))
    r_max = float(spec.r_in(spec.height)) + 0.01
    xs = np.arange(-r_max, r_max, spacing)
    zs = np.arange(spec.base + margin + spacing / 2, spec.height, spacing)
    pts = []
    for z in zs:
        rin = float(spec.r_in(z)) - margin
        X, Y = np.meshgrid(xs, xs, indexing="ij")
        ok = X * X + Y * Y < rin * rin
        layer = np.stack([X[ok], Y[ok], np.full(ok.sum(), z)], 1)
        pts.append(layer)
        if sum(len(p) for p in pts) >= n_target:
            break
    P = np.concatenate(pts, 0)[:n_target]
    P[:, :2] += rng.uniform(-0.05, 0.05, (len(P), 2)) * spacing
    return P.astype(np.float32)


def add_water_particles(stage, path, system_path, points_world: np.ndarray, spacing: float):
    from omni.physx.scripts import particleUtils
    pts = UsdGeom.Points.Define(stage, path)
    pts.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(points_world.astype(np.float32)))
    pts.CreateWidthsAttr(Vt.FloatArray.FromNumpy(np.full(len(points_world), spacing, np.float32)))
    pts.CreateVelocitiesAttr(Vt.Vec3fArray.FromNumpy(np.zeros_like(points_world, dtype=np.float32)))
    particleUtils.configure_particle_set(pts.GetPrim(), Sdf.Path(system_path), True, True, 0, 0.0,
                                         WATER["api_density"] or WATER["mass_density"] * WATER["rho_phys"] / 1000.0)
    return pts


# ------------------------------------------------------------------------------------------ studio
def add_studio(stage, root="/World/Studio", table_top_z=0.0, hdri=None):
    """Neutral photo studio: wooden table top, grey floor, cyclorama, HDRI dome + soft key/rim lights."""
    UsdGeom.Xform.Define(stage, root)
    wood = pbr_material(stage, root + "/Looks/tabletop", (0.36, 0.25, 0.17), rough=0.42)
    floor = pbr_material(stage, root + "/Looks/floor", (0.32, 0.32, 0.33), rough=0.8)
    cyc = pbr_material(stage, root + "/Looks/cyc", (0.62, 0.63, 0.65), rough=0.9)
    pm = physics_material(stage, root + "/PhysMat/table", 0.5, 0.45, 0.0)
    top = add_box(stage, root + "/table_top", (0.0, 0.0, table_top_z - 0.02), (0.70, 0.45, 0.02))
    bind_render_material(top.GetPrim(), str(wood.GetPath()))
    bind_physics_material(top.GetPrim(), str(pm.GetPath()))
    collision_offsets(top.GetPrim(), 0.004, 0.0)
    fl = add_box(stage, root + "/floor", (0.0, 0.0, table_top_z - 0.76), (6.0, 6.0, 0.01))
    bind_render_material(fl.GetPrim(), str(floor.GetPath()))
    for i, (cx, cy) in enumerate([(-0.62, -0.38), (0.62, -0.38), (-0.62, 0.38), (0.62, 0.38)]):
        leg = add_box(stage, f"{root}/leg{i}", (cx, cy, table_top_z - 0.39), (0.025, 0.025, 0.35), collide=False)
        bind_render_material(leg.GetPrim(), str(wood.GetPath()))
    back = add_box(stage, root + "/cyc_back", (0.0, 2.2, table_top_z + 0.5), (4.0, 0.01, 2.0), collide=False)
    bind_render_material(back.GetPrim(), str(cyc.GetPath()))
    dome = UsdLux.DomeLight.Define(stage, root + "/dome")
    dome.CreateIntensityAttr(700.0)
    if hdri:
        dome.CreateTextureFileAttr(hdri)
        dome.CreateTextureFormatAttr("latlong")
    key = UsdLux.RectLight.Define(stage, root + "/key")
    key.CreateWidthAttr(1.2); key.CreateHeightAttr(0.8); key.CreateIntensityAttr(9000.0)
    key.CreateColorAttr(Gf.Vec3f(1.0, 0.97, 0.92))
    _aim(key, (-1.2, -1.4, table_top_z + 1.6), (0, 0, table_top_z + 0.1))
    rim = UsdLux.RectLight.Define(stage, root + "/rim")
    rim.CreateWidthAttr(0.6); rim.CreateHeightAttr(1.6); rim.CreateIntensityAttr(14000.0)
    rim.CreateColorAttr(Gf.Vec3f(0.92, 0.96, 1.0))
    _aim(rim, (1.3, 1.6, table_top_z + 0.9), (0, 0, table_top_z + 0.1))
    return top


def _aim(xf, eye, target):
    """Point a light/camera (-Z forward, +Y up in local frame) from eye to target, world Z up."""
    eye, target = np.asarray(eye, float), np.asarray(target, float)
    m = Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*target), Gf.Vec3d(0, 0, 1)).GetInverse()
    q = m.ExtractRotation().GetQuat()
    set_pose(xf, eye, (q.GetReal(), *q.GetImaginary()))


def look_at_quat(eye, target, up=(0, 0, 1)):
    m = Gf.Matrix4d().SetLookAt(Gf.Vec3d(*map(float, eye)), Gf.Vec3d(*map(float, target)),
                                Gf.Vec3d(*map(float, up))).GetInverse()
    q = m.ExtractRotation().GetQuat()
    return (q.GetReal(), *q.GetImaginary())


# ------------------------------------------------------------------------------------------ math
def quat_mul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return (w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2)


def quat_axis_angle(axis, ang):
    axis = np.asarray(axis, float) / np.linalg.norm(axis)
    s = math.sin(ang / 2)
    return (math.cos(ang / 2), axis[0] * s, axis[1] * s, axis[2] * s)


def quat_rotate(q, v):
    w, x, y, z = q
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                  [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                  [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])
    return R @ np.asarray(v, float)
