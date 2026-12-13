#!/usr/bin/env python3
"""Build the Isaac-ready USD assets for the OpenYAM bench hardware kit.

    source /tmp/yamvenv/bin/activate            # usd-core, trimesh, numpy, manifold3d
    python assets/kit/tools/build_kit.py        # writes assets/kit/usd/*.usda and the README param tables

Assets (all SI: metres, kilograms; upAxis Z; metersPerUnit 1; kilogramsPerUnit 1; kind=component):
  usd/lift_base.usda      /lift_base      Wheeled Lift Base ACC-LIFTBASE (static collider, height variants)
  usd/devbox.usda         /devbox         Anvil Devbox 2.0 tower (rigid body, 10 kg)
  usd/camera_module.usda  /camera_module  Anvil 60 FPS camera module, Sony IMX678 (rigid body + UsdGeom.Camera, lens variants)
  usd/quest3s.usda        /quest3s        Meta Quest 3S teleop kit (5 rigid bodies laid out on z=0)

Every number lives in PARAMS below as V(value, confidence, source). Confidence is one of
  official                    stated by Anvil / Meta / Sony
  derived-from-official-CAD   Anvil's (or i2rt's) own CAD; for the lift base the numbers Anvil's CAD gives in their sim
  measured-from-photo         scaled from a product/doc photo (see /tmp/yam-research/kit.md for the scale refs)
  inferred                    reasoning or a typical value; measure these first (README lists what to measure)
The README "Parameters" section between the BEGIN/END markers is regenerated from PARAMS by this script.

All geometry is our own parametric modelling (manifold3d CSG + hulls). No third-party meshes.
"""
from __future__ import annotations

import math
import re
from pathlib import Path

import numpy as np
import trimesh
from manifold3d import CrossSection as CS
from manifold3d import JoinType
from manifold3d import Manifold as M
from manifold3d import OpType
from pxr import Gf, Kind, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade, Vt

HERE = Path(__file__).resolve().parent
KIT = HERE.parent
USD_DIR = KIT / "usd"


class V:
    """A parameter: value + confidence + source (+ unit, note)."""

    def __init__(self, v, conf, src, unit="m", note=""):
        self.v, self.conf, self.src, self.unit, self.note = v, conf, src, unit, note

    def __repr__(self):
        return f"V({self.v!r}, {self.conf!r})"


OFF, CAD, PHOTO, INF = "official", "derived-from-official-CAD", "measured-from-photo", "inferred"
# Source keys (full URLs in README "Sources"):
#   anvil-cad  Anvil's own CAD numbers for the lift base as used in Anvil's sim
#   docs       https://docs.anvil.bot/llms-full.txt          p-lift / p-devbox / p-cam / p-quest  shop.anvil.bot product pages
#   img-XXXX   shop / docs photos (kit.md "Sources")          cad-cam  anvil-gripper-hw camera.stp (CAD)
#   sony       IMX678 flyer      meta-q3s / meta-tp  Meta product pages      vrc  vr-compare.com (estimate)
#   intr       /tmp/yam-research/intrinsics.json (FOV -> intrinsics, kit.md §4)

PARAMS = {
    # ------------------------------------------------------------------ Wheeled Lift Base (ACC-LIFTBASE)
    # Frame: origin = floor point under the column axis, +X = robot forward, Z up.
    # "lift frame" (Anvil sim) z=0 = top of base plate = floor_to_plate_top above the floor.
    "lift_base": {
        "floor_to_plate_top": V(0.104, CAD, "anvil-cad"),                    # base plate top above floor
        "base_plate_x": V((-0.365, 0.150), CAD, "anvil-cad"),                # x extent (column axis at 0)
        "base_plate_half_y": V(0.19, CAD, "anvil-cad"),                      # y = ±0.19 (0.38 wide)
        "base_plate_t": V(0.008, CAD, "anvil-cad"),                          # z -0.008..0 in lift frame
        "base_plate_corner_r": V(0.012, INF, "img-5017 (rounded corners visible)"),
        "caster_count": V(4, PHOTO, "img-5017, img-5022", unit="-"),
        "caster_inset": V(0.035, CAD, "anvil-cad (~0.035)"),                 # wheel-swivel axis inset from plate corner
        "caster_wheel_d": V(0.075, CAD, "anvil-cad (~0.075)"),
        "caster_wheel_w": V(0.026, INF, "typical 75 mm plate caster"),
        "caster_swivel_lead": V(0.020, INF, "typical swivel offset"),        # wheel axle trails the swivel axis
        "caster_mount_plate": V((0.062, 0.052, 0.004), INF, "typical 75 mm plate caster"),
        "caster_brake": V("total-lock", PHOTO, "img-5017 (pedal on each caster)", unit="-"),
        "leveling_foot_count": V(2, CAD, "anvil-cad", unit="-"),
        "leveling_foot_pad_d": V(0.060, CAD, "anvil-cad (~0.06)"),
        "leveling_foot_x": V((0.120, -0.120), INF, "near column front/back per anvil-cad; kept inside the plate"),
        "leveling_foot_clearance": V(0.005, INF, "pads retracted, casters carry the load"),
        "flange_size": V((0.22, 0.22, 0.008), CAD, "anvil-cad"),             # white foot flange under the column
        "outer_col_size": V(0.20, CAD, "anvil-cad"),                         # square tube
        "outer_col_z": V((0.0, 0.34), CAD, "anvil-cad"),                     # lift frame
        "outer_col_corner_r": V(0.010, INF, "img-5017"),
        "collar_h": V(0.022, PHOTO, "img-5017 (light grey band at the stage joint)"),
        "inner_col_size": V(0.114, CAD, "anvil-cad"),
        "inner_col_visible_from_mid": V(0.15, CAD, "anvil-cad"),             # lift frame z at mid stroke
        "top_plate_x": V((-0.23, 0.15), CAD, "anvil-cad"),
        "top_plate_half_y": V(0.14, CAD, "anvil-cad"),
        "top_plate_t": V(0.008, CAD, "anvil-cad"),
        "top_plate_top_mid": V(0.588, CAD, "anvil-cad"),                     # lift frame, mid stroke => 0.692 above floor
        "top_plate_cutout": V((0.052, 0.024), INF, "img-5017 (3 cut-outs at -X end, cosmetic)"),
        "stroke": V(0.30, CAD, "anvil-cad"),
        "height_min": V(0.542, CAD, "anvil-cad"),                            # top plate surface above floor
        "height_max": V(0.842, CAD, "anvil-cad"),
        "height_default": V(0.692, CAD, "anvil-cad"),
        "mass": V(21.7, OFF, "docs (Wheeled Lift Base table); shop text + Shopify say 18 kg", unit="kg"),
        "mass_shop": V(18.0, OFF, "p-lift", unit="kg"),
        "payload": V(40.0, OFF, "docs", unit="kg"),
        "wheels_powered": V(False, OFF, "p-lift ('not a robot mobile base')", unit="-"),
        # Devbox stands on the base plate behind the column (p-lift, img-5022). The 0.355 m deep tower only fits
        # with its depth along Y; screen facing -X (outward), front facing -Y.
        "devbox_mount_xy": V((-0.245, 0.0), INF, "fits plate behind column; img-5015/5022"),
        "devbox_mount_yaw_deg": V(-90.0, INF, "screen faces outward (-X); front faces -Y", unit="deg"),
    },
    # ------------------------------------------------------------------ Anvil Devbox 2.0
    # Frame: origin = bottom centre (floor contact), +X = front face, Z up, +Y = device's own left.
    "devbox": {
        "body": V((0.355, 0.180, 0.326), PHOTO, "D inferred (kit.md §3); W,H img-diag @2.72 px/mm"),  # D(X), W(Y), H(Z)
        "body_depth_conf": V(0.355, INF, "13.3in screen spans ~85-88% of the side (img-5051)"),
        "edge_r": V(0.003, INF, "folded steel edges"),
        "foot": V((0.020, 0.005), INF, "rubber feet dia, height"),
        "handle": V((0.180, 0.040, 0.022), PHOTO, "img-5051/5043: length (X), height, grip dia"),
        "mass": V(10.0, OFF, "docs Devbox tech-spec table (marketing table says 10 lbs; Shopify 18 kg)", unit="kg"),
        "com_z_frac": V(0.45, INF, "PSUs low in chassis", unit="-"),
        # screen: 13.3in 16:9 on the side panel that is on the LEFT when you face the front (img-5051).
        # In this frame (+X front, Z up) that side is -Y. screen_side = -1 => -Y face.
        "screen_side": V(-1, PHOTO, "img-5051 (left side panel seen from the front)", unit="sign"),
        "screen_bezel": V((0.310, 0.195, 0.012), INF, "13.3in panel + bezel (kit.md §3)"),
        "screen_active": V((0.2944, 0.1656), OFF, "13.3in 16:9 active area"),
        "screen_top_gap": V(0.015, PHOTO, "img-5051"),
        "screen_rear_gap": V(0.010, PHOTO, "img-5051, img-5043"),
        "bay_cover": V((0.146, 0.0415), OFF, "5.25in bay bezel (2x, img-5051)"),
        "rear_io_shield": V((0.04445, 0.15875), OFF, "ATX I/O shield (img-diag scale ref)"),
        "rear_psu_face": V((0.086, 0.150), OFF, "ATX PSU, vertical (img-diag)"),
        "pcie_pitch": V(0.02032, OFF, "PCIe slot pitch"),
        "rear_robot_ports_uz": V((0.149, 0.091), PHOTO, "img-diag re-measured: u from rear-left edge, z above body bottom"),
        "rear_robot_switch_uz": V((0.152, 0.047), PHOTO, "img-diag re-measured (kit.yaml had z 105; diagram gives ~47)"),
        "rear_robot_switch": V((0.028, 0.021), PHOTO, "img-diag (bezel); rocker ~0.022 x 0.016"),
    },
    # ------------------------------------------------------------------ 60 FPS camera module (Sony IMX678)
    # Frame: origin = optical centre at the lens front, +X = optical axis (looking direction), Z up (housing
    # "top" = side with the two pin holes), Y left. ROS optical frame (z fwd, x right, y down) = child `optical`.
    "camera_module": {
        "housing": V((0.0175, 0.036, 0.036), CAD, "cad-cam camera.stp (36 x 36 x 17.5)"),   # X (thick), Y, Z
        "front_lip": V(0.0035, PHOTO, "p-cam DSCF3781 (stepped front plate)"),
        "rear_fins": V((0.0055, 5), PHOTO, "kit.yaml housing_colour (finned rear heat sink): depth, count"),
        "boss": V((0.018, 0.0115, 0.006), CAD, "cad-cam: OD, bore (M12), protrusion"),
        "lens_barrel": V((0.014, 0.012), PHOTO, "p-cam / img-4997: dia, length beyond boss (lens-dependent ±5 mm)"),
        "usb_stub": V((0.016, 0.011, 0.014), INF, "screw-lock USB plug body (X, Y, Z)"),
        "mass": V(0.15, OFF, "docs (Shopify ships 0.1 kg)", unit="kg"),
        "sensor": V("Sony IMX678 1/1.8in, 2.0 um, 3856x2176 active", OFF, "sony", unit="-"),
        "h_aperture_mm": V(20.955, INF, "Isaac/USD default 35mm-equiv aperture; only the FOV matters", unit="mm"),
        "std_hfov": V(82.0, OFF, "docs (standard lens 92/82/57 d/h/v)", unit="deg"),
        "std_vfov": V(57.0, OFF, "docs", unit="deg"),
        "pfe_vfov": V(78.0, OFF, "docs (pseudo-fisheye 151/133/78)", unit="deg"),
        "fe_vfov": V(88.0, OFF, "docs (fisheye 186/149/88)", unit="deg"),
        "f_px_720p": V({"fisheye": 471.1, "pseudo_fisheye": 545.9, "standard": 702.8}, INF, "intr (kit.md §4)", unit="px"),
        "c_px_720p": V((639.5, 359.5), INF, "intr (ideal centre)", unit="px"),
    },
    # ------------------------------------------------------------------ Meta Quest 3S teleop kit
    "quest3s": {
        "headset": V((0.1425, 0.1915, 0.102), INF, "vrc 191.5 x 102 x 142.5 (estimate): D(X), W(Y), H(Z)"),
        "headset_mass": V(0.514, OFF, "meta-q3s", unit="kg"),
        "strap_loop": V((0.19, 0.17, 0.032), INF, "simplified head-strap loop: length behind headset, width, band height"),
        "controller": V((0.095, 0.070, 0.130), INF, "kit.md §5 130 x 70 x 95 ±15: depth(X), width(Y), height(Z) upright"),
        "controller_mass": V(0.103, OFF, "meta-tp (unclear if incl. AA ~0.023 kg)", unit="kg"),
        "adapter": V((0.045, 0.045, 0.028), INF, "20 W USB-C brick (p-quest)"),
        "adapter_mass": V(0.060, INF, "typical 20 W USB-C brick", unit="kg"),
        "splitter": V((0.060, 0.025, 0.012), INF, "kit.md §5 (dims unpublished)"),
        "splitter_mass": V(0.020, INF, "typical inline USB-C splitter", unit="kg"),
        "layout": V({"headset": (0.0, 0.0), "controller_left": (0.03, 0.20), "controller_right": (0.03, -0.20),
                     "power_adapter": (0.17, 0.07), "pd_splitter": (0.17, -0.07)}, INF, "display layout (ours)", unit="m (x,y)"),
    },
}
P = PARAMS


def pv(asset, key):
    return PARAMS[asset][key].v


# =========================================================================== geometry helpers (manifold3d)
SEG = 48


def box(sx, sy, sz, c=(0, 0, 0)):
    return M.cube((sx, sy, sz), True).translate(tuple(c))


def rbox(sx, sy, sz, r, c=(0, 0, 0), seg=16):
    """Box with all edges rounded (radius r): hull of 8 spheres."""
    r = min(r, sx / 2 - 1e-6, sy / 2 - 1e-6, sz / 2 - 1e-6)
    if r <= 1e-6:
        return box(sx, sy, sz, c)
    s = M.sphere(r, seg)
    pts = [s.translate((ix * (sx / 2 - r), iy * (sy / 2 - r), iz * (sz / 2 - r))) for ix in (-1, 1) for iy in (-1, 1) for iz in (-1, 1)]
    return M.batch_hull(pts).translate(tuple(c))


def rrect(sx, sy, rc, seg=SEG):
    """Rounded rectangle cross-section centred at the origin."""
    rc = min(rc, sx / 2 - 1e-6, sy / 2 - 1e-6)
    if rc <= 1e-6:
        return CS.square((sx, sy), True)
    return CS.square((sx - 2 * rc, sy - 2 * rc), True).offset(rc, JoinType.Round, 2.0, seg)


def slab(sx, sy, sz, rc=0.0, bevel=0.0, c=(0, 0, 0), seg=SEG):
    """Plate: rounded vertical corners (rc) + chamfered top/bottom edges (bevel). Centred at c."""
    if bevel <= 1e-6:
        m = rrect(sx, sy, rc, seg).extrude(sz).translate((0, 0, -sz / 2))
    else:
        b = min(bevel, sz / 2 - 1e-6)
        core = rrect(sx, sy, rc, seg).extrude(sz - 2 * b).translate((0, 0, -sz / 2 + b))
        cap = rrect(sx - 2 * b, sy - 2 * b, max(rc - b, 0.0), seg).extrude(sz).translate((0, 0, -sz / 2))
        m = M.batch_hull([core, cap])
    return m.translate(tuple(c))


def cyl(r, h, c=(0, 0, 0), axis="z", seg=SEG, r2=None):
    m = M.cylinder(h, r, r if r2 is None else r2, seg, True)
    return orient(m, axis).translate(tuple(c))


def tube(ro, ri, h, c=(0, 0, 0), axis="z", seg=SEG):
    return orient(M.cylinder(h, ro, ro, seg, True) - M.cylinder(h * 1.2, ri, ri, seg, True), axis).translate(tuple(c))


def revolve(profile, c=(0, 0, 0), axis="z", seg=SEG):
    """profile: list of (r, z) points (CCW). Revolved about Z, then oriented."""
    return orient(CS([np.asarray(profile, dtype=float)]).revolve(seg), axis).translate(tuple(c))


def orient(m, axis):
    if axis == "z":
        return m
    if axis == "x":
        return m.rotate((0, 90, 0))
    if axis == "y":
        return m.rotate((-90, 0, 0))
    raise ValueError(axis)


def pill(w, h, d, c=(0, 0, 0), axis="x", seg=24):
    """Stadium (pill) of width w, height h (h >= w, long axis = Z), extruded d along `axis` (x or y)."""
    r = w / 2
    cs = CS.batch_hull([CS.circle(r, seg).translate((0, h / 2 - r)), CS.circle(r, seg).translate((0, -(h / 2 - r)))])
    m = cs.extrude(d).translate((0, 0, -d / 2))  # in XY plane, extruded along Z; long axis = Y
    if axis == "x":
        m = m.rotate((0, 90, 0)).rotate((90, 0, 0))  # depth -> X, long axis -> Z
    elif axis == "y":
        m = m.rotate((90, 0, 0))  # long axis -> Z, depth -> Y
    return m.translate(tuple(c))


def union(ms):
    ms = [m for m in ms if m is not None]
    return M.batch_boolean(ms, OpType.Add) if len(ms) > 1 else ms[0]


def hull(ms):
    return M.batch_hull(ms)


def to_tm(m, smooth_deg=35.0, flat_facets=True):
    me = m.to_mesh()
    v = np.asarray(me.vert_properties, dtype=np.float64)[:, :3]
    f = np.asarray(me.tri_verts, dtype=np.int64)
    tm = trimesh.Trimesh(v, f, process=True)
    if smooth_deg is None:
        return tm
    # large coplanar facets keep flat normals; bevels/cylinders get smoothed normals
    return trimesh.graph.smooth_shade(tm, angle=math.radians(smooth_deg), facet_minarea=150.0 if flat_facets else None)


def xf(m, rot=(0, 0, 0), t=(0, 0, 0)):
    return m.rotate(tuple(float(a) for a in rot)).translate(tuple(float(a) for a in t))


# =========================================================================== materials (UsdPreviewSurface)
# Finishes only — no debug tints. Colours are linear-ish base colours chosen for the real finish.
MATERIALS = {
    # metals
    "brushed_aluminium": dict(color=(0.86, 0.86, 0.87), metallic=1.0, roughness=0.30, note="brushed 5052/6061 aluminium plate"),
    "anodised_aluminium": dict(color=(0.80, 0.81, 0.83), metallic=1.0, roughness=0.42, note="silver anodised extrusion (outer column)"),
    "anodised_light": dict(color=(0.84, 0.85, 0.86), metallic=0.85, roughness=0.45, note="light grey/white anodised inner stage"),
    "beadblast_aluminium": dict(color=(0.84, 0.84, 0.85), metallic=1.0, roughness=0.55, note="bead-blasted silver anodised (camera housing)"),
    "zinc_plated": dict(color=(0.74, 0.75, 0.77), metallic=1.0, roughness=0.28, note="zinc-plated steel (caster forks)"),
    "stainless": dict(color=(0.62, 0.62, 0.63), metallic=1.0, roughness=0.25, note="stainless fasteners"),
    "nickel": dict(color=(0.70, 0.70, 0.70), metallic=1.0, roughness=0.20, note="nickel-plated connector shells"),
    "pcie_steel": dict(color=(0.72, 0.73, 0.74), metallic=1.0, roughness=0.35, note="zinc-plated PCIe brackets / I/O shield"),
    # coatings / plastics
    "white_powdercoat": dict(color=(0.88, 0.88, 0.87), metallic=0.0, roughness=0.55, note="white powder-coated steel flange"),
    "grey_plastic": dict(color=(0.66, 0.67, 0.68), metallic=0.0, roughness=0.50, note="light grey plastic collar"),
    "black_textured_steel": dict(color=(0.022, 0.022, 0.024), metallic=0.0, roughness=0.72, note="matte textured black powder coat"),
    "black_plastic": dict(color=(0.03, 0.03, 0.03), metallic=0.0, roughness=0.50, note="black ABS"),
    "black_plastic_gloss": dict(color=(0.02, 0.02, 0.02), metallic=0.0, roughness=0.25, note="glossy black plastic"),
    "black_rubber": dict(color=(0.025, 0.025, 0.025), metallic=0.0, roughness=0.88, note="black rubber"),
    "black_anodised": dict(color=(0.03, 0.03, 0.032), metallic=0.6, roughness=0.45, note="black anodised lens barrel"),
    "port_dark": dict(color=(0.012, 0.012, 0.012), metallic=0.0, roughness=0.80, note="port interiors"),
    "screen_glass": dict(color=(0.010, 0.010, 0.012), metallic=0.0, roughness=0.04, clearcoat=1.0, clearcoatRoughness=0.02, note="glossy touchscreen glass (off)"),
    "lens_glass": dict(color=(0.012, 0.012, 0.015), metallic=0.0, roughness=0.03, clearcoat=1.0, clearcoatRoughness=0.01, note="coated lens front element"),
    "red_switch": dict(color=(0.62, 0.035, 0.03), metallic=0.0, roughness=0.35, note="red robot-power rocker (real part colour)"),
    "usb3_blue": dict(color=(0.03, 0.18, 0.55), metallic=0.0, roughness=0.45, note="USB 3.x port tongue (real part colour)"),
    "led_green": dict(color=(0.10, 0.45, 0.15), metallic=0.0, roughness=0.20, note="green power-LED lens (real part colour)"),
    "led_red": dict(color=(0.45, 0.06, 0.05), metallic=0.0, roughness=0.20, note="red HDD-LED lens (real part colour)"),
    "white_plastic": dict(color=(0.89, 0.89, 0.88), metallic=0.0, roughness=0.42, note="matte white PC/ABS (Quest)"),
    "white_plastic_gloss": dict(color=(0.90, 0.90, 0.89), metallic=0.0, roughness=0.22, note="glossy white plastic"),
    "dark_grey_plastic": dict(color=(0.05, 0.05, 0.055), metallic=0.0, roughness=0.45, note="dark grey plastic"),
    "facial_foam": dict(color=(0.045, 0.045, 0.048), metallic=0.0, roughness=0.92, note="facial interface foam/fabric"),
    "strap_fabric": dict(color=(0.84, 0.84, 0.83), metallic=0.0, roughness=0.90, note="white woven strap"),
    "sensor_glass": dict(color=(0.008, 0.008, 0.010), metallic=0.0, roughness=0.08, clearcoat=1.0, clearcoatRoughness=0.03, note="tracking-camera windows"),
}
# physics materials (friction, restitution) bound with purpose "physics" to collision prims
PHYS_MATERIALS = {
    "steel": (0.45, 0.40, 0.05),
    "aluminium": (0.45, 0.40, 0.05),
    "rubber": (0.90, 0.80, 0.10),
    "plastic": (0.50, 0.40, 0.10),
}


def quat_from_rows(rows):
    """Quaternion (Gf.Quatf) for a rotation given by the images of the child X, Y, Z axes in the parent frame."""
    m = Gf.Matrix4d(1.0)
    m.SetRow3(0, Gf.Vec3d(*rows[0]))
    m.SetRow3(1, Gf.Vec3d(*rows[1]))
    m.SetRow3(2, Gf.Vec3d(*rows[2]))
    q = m.ExtractRotationQuat()
    return Gf.Quatf(float(q.GetReal()), Gf.Vec3f(*[float(x) for x in q.GetImaginary()]))


def quat_z(deg):
    r = Gf.Rotation(Gf.Vec3d(0, 0, 1), deg).GetQuat()
    return Gf.Quatf(float(r.GetReal()), Gf.Vec3f(*[float(x) for x in r.GetImaginary()]))


def set_xf(prim, t=None, q=None, s=None):
    x = UsdGeom.Xformable(prim)
    x.ClearXformOpOrder()
    if t is not None:
        x.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Vec3d(*[float(a) for a in t]))
    if q is not None:
        x.AddOrientOp(UsdGeom.XformOp.PrecisionFloat).Set(q)
    if s is not None:
        x.AddScaleOp(UsdGeom.XformOp.PrecisionFloat).Set(Gf.Vec3f(*[float(a) for a in s]))


class Asset:
    """One USD asset file: root Xform (kind=component), Looks, mesh parts grouped per prim, collision helpers."""

    def __init__(self, name, doc):
        self.name = name
        self.path = USD_DIR / f"{name}.usda"
        if self.path.exists():
            self.path.unlink()
        self.stage = Usd.Stage.CreateNew(str(self.path))
        st = self.stage
        UsdGeom.SetStageUpAxis(st, UsdGeom.Tokens.z)
        UsdGeom.SetStageMetersPerUnit(st, 1.0)
        UsdPhysics.SetStageKilogramsPerUnit(st, 1.0)
        self.root = UsdGeom.Xform.Define(st, f"/{name}").GetPrim()
        st.SetDefaultPrim(self.root)
        Usd.ModelAPI(self.root).SetKind(Kind.Tokens.component)
        st.GetRootLayer().documentation = doc
        UsdGeom.Scope.Define(st, f"/{name}/Looks")
        self.mats: dict[str, UsdShade.Material] = {}
        self.pmats: dict[str, UsdShade.Material] = {}
        self.parts: dict[str, list] = {}
        self.part_mat: dict[str, str] = {}

    # ---------------------------------------------------------------- materials
    def mat(self, key):
        if key in self.mats:
            return self.mats[key]
        d = MATERIALS[key]
        m = UsdShade.Material.Define(self.stage, f"/{self.name}/Looks/{key}")
        sh = UsdShade.Shader.Define(self.stage, f"/{self.name}/Looks/{key}/PreviewSurface")
        sh.CreateIdAttr("UsdPreviewSurface")
        sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*d["color"]))
        sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(float(d["metallic"]))
        sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(float(d["roughness"]))
        sh.CreateInput("useSpecularWorkflow", Sdf.ValueTypeNames.Int).Set(0)
        sh.CreateInput("ior", Sdf.ValueTypeNames.Float).Set(1.5)
        if d.get("clearcoat"):
            sh.CreateInput("clearcoat", Sdf.ValueTypeNames.Float).Set(float(d["clearcoat"]))
            sh.CreateInput("clearcoatRoughness", Sdf.ValueTypeNames.Float).Set(float(d.get("clearcoatRoughness", 0.01)))
        m.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
        m.GetPrim().SetDocumentation(d["note"])
        self.mats[key] = m
        return m

    def pmat(self, key):
        if key in self.pmats:
            return self.pmats[key]
        sf, df, rest = PHYS_MATERIALS[key]
        m = UsdShade.Material.Define(self.stage, f"/{self.name}/Looks/phys_{key}")
        api = UsdPhysics.MaterialAPI.Apply(m.GetPrim())
        api.CreateStaticFrictionAttr(sf)
        api.CreateDynamicFrictionAttr(df)
        api.CreateRestitutionAttr(rest)
        self.pmats[key] = m
        return m

    # ---------------------------------------------------------------- visual meshes
    def add(self, path, matkey, m, smooth=35.0, flat_facets=True):
        """Queue a manifold under prim `path` (relative to root). Parts with the same path are merged."""
        if path not in self.parts:
            self.parts[path] = []
            self.part_mat[path] = matkey
        assert self.part_mat[path] == matkey, (path, matkey)
        self.parts[path].append(to_tm(m, smooth, flat_facets))

    def flush(self):
        for rel, tms in self.parts.items():
            tm = trimesh.util.concatenate(tms)
            self._ensure_parents(rel)
            mesh = UsdGeom.Mesh.Define(self.stage, f"/{self.name}/{rel}")
            v = np.asarray(tm.vertices, dtype=np.float32)
            n = np.asarray(tm.vertex_normals, dtype=np.float32)
            f = np.asarray(tm.faces, dtype=np.int32)
            mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(v))
            mesh.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(n))
            mesh.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
            mesh.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(f), 3, dtype=np.int32)))
            mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(f.reshape(-1)))
            mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
            mesh.CreateExtentAttr([Gf.Vec3f(*[float(a) for a in v.min(0)]), Gf.Vec3f(*[float(a) for a in v.max(0)])])
            mesh.CreateDisplayColorAttr([Gf.Vec3f(*MATERIALS[self.part_mat[rel]]["color"])])
            mesh.CreateDoubleSidedAttr(False)
            UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(self.mat(self.part_mat[rel]))
        self.parts.clear()

    def _ensure_parents(self, rel):
        parts = rel.split("/")[:-1]
        cur = f"/{self.name}"
        for p in parts:
            cur += "/" + p
            if not self.stage.GetPrimAtPath(cur):
                UsdGeom.Xform.Define(self.stage, cur)

    def xform(self, rel, t=None, q=None, s=None, doc=None):
        self._ensure_parents(rel + "/x")
        prim = self.stage.GetPrimAtPath(f"/{self.name}/{rel}")
        if t is not None or q is not None or s is not None:
            set_xf(prim, t, q, s)
        if doc:
            prim.SetDocumentation(doc)
        return prim

    # ---------------------------------------------------------------- collision
    def _coll_common(self, prim, phys):
        UsdGeom.Imageable(prim).CreatePurposeAttr(UsdGeom.Tokens.guide)
        UsdPhysics.CollisionAPI.Apply(prim)
        if phys:
            UsdShade.MaterialBindingAPI.Apply(prim).Bind(self.pmat(phys), UsdShade.Tokens.weakerThanDescendants, "physics")

    def coll_box(self, rel, size, center, q=None, phys="steel"):
        self._ensure_parents(rel)
        cube = UsdGeom.Cube.Define(self.stage, f"/{self.name}/{rel}")
        cube.CreateSizeAttr(1.0)
        set_xf(cube.GetPrim(), center, q, size)
        cube.CreateExtentAttr([Gf.Vec3f(-0.5, -0.5, -0.5), Gf.Vec3f(0.5, 0.5, 0.5)])
        self._coll_common(cube.GetPrim(), phys)
        return cube.GetPrim()

    def coll_hull(self, rel, ms, phys="plastic"):
        """Convex hull collider of one or more manifolds (authored as the hull mesh; approximation convexHull)."""
        self._ensure_parents(rel)
        tm = to_tm(M.batch_hull(ms) if isinstance(ms, (list, tuple)) else M.batch_hull([ms]), None)
        h = kdop_hull(tm.convex_hull, 60)
        mesh = UsdGeom.Mesh.Define(self.stage, f"/{self.name}/{rel}")
        v = np.asarray(h.vertices, dtype=np.float32)
        f = np.asarray(h.faces, dtype=np.int32)
        mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(v))
        mesh.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(f), 3, dtype=np.int32)))
        mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(f.reshape(-1)))
        mesh.CreateExtentAttr([Gf.Vec3f(*[float(a) for a in v.min(0)]), Gf.Vec3f(*[float(a) for a in v.max(0)])])
        mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
        self._coll_common(mesh.GetPrim(), phys)
        UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr(UsdPhysics.Tokens.convexHull)
        return mesh.GetPrim(), h

    def save(self):
        self.flush()
        self.stage.GetRootLayer().Save()
        return self.path


def kdop_hull(h, max_verts=60):
    """Conservative low-vertex collision hull: the 26-DOP (axis, edge and corner directions of the body frame) that
    encloses the exact hull. PhysX cooks at most 64 hull vertices; a dense hull simplified by PhysX (or by vertex
    sampling) left sliver faces and let flat-bottomed bodies rest tilted / sunk 1-5 mm. The k-DOP keeps flat faces
    exact (bottom, sides) and only bevels rounded edges outward (<= r*(1-cos 22.5deg))."""
    v = np.asarray(h.vertices)
    if len(v) <= max_verts:
        return h
    from scipy.spatial import HalfspaceIntersection

    dirs = np.array([(i, j, k) for i in (-1, 0, 1) for j in (-1, 0, 1) for k in (-1, 0, 1) if (i, j, k) != (0, 0, 0)], float)
    dirs /= np.linalg.norm(dirs, axis=1)[:, None]
    offs = (v @ dirs.T).max(axis=0)
    hs = np.hstack([dirs, -offs[:, None]])  # A x + b <= 0
    inter = HalfspaceIntersection(hs, v.mean(axis=0))
    out = trimesh.Trimesh(inter.intersections).convex_hull
    out.merge_vertices(digits_vertex=7)
    if len(out.vertices) > 64:
        return reduce_hull(h, max_verts)
    return out


def reduce_hull(h, max_verts=60):
    """Convex hull with <= max_verts vertices (PhysX cooks at most 64; letting PhysX simplify a dense hull moved the
    headset's bottom up to 5 mm). Keeps every vertex on the bottom face (resting contact) and the axis extremes, then
    farthest-point samples the rest."""
    v = np.asarray(h.vertices)
    if len(v) <= max_verts:
        return h
    keep = list(np.where(v[:, 2] < v[:, 2].min() + 2e-4)[0])
    if len(keep) > max_verts // 3:  # thin out a dense bottom ring evenly
        keep = list(np.asarray(keep)[np.linspace(0, len(keep) - 1, max_verts // 3).astype(int)])
    for ax in range(3):
        keep += [int(np.argmin(v[:, ax])), int(np.argmax(v[:, ax]))]
    keep = list(dict.fromkeys(keep))
    d = np.min(np.linalg.norm(v[:, None, :] - v[keep][None], axis=2), axis=1)
    while len(keep) < max_verts:
        i = int(np.argmax(d))
        keep.append(i)
        d = np.minimum(d, np.linalg.norm(v - v[i], axis=1))
    return trimesh.Trimesh(v[keep]).convex_hull


def set_mass(prim, mass, com, inertia):
    api = UsdPhysics.MassAPI.Apply(prim)
    api.CreateMassAttr(float(mass))
    api.CreateCenterOfMassAttr(Gf.Vec3f(*[float(a) for a in com]))
    api.CreateDiagonalInertiaAttr(Gf.Vec3f(*[float(a) for a in inertia]))
    api.CreatePrincipalAxesAttr(Gf.Quatf(1, 0, 0, 0))


def box_inertia(m, sx, sy, sz):
    return (m / 12 * (sy * sy + sz * sz), m / 12 * (sx * sx + sz * sz), m / 12 * (sx * sx + sy * sy))


def params_custom(asset):
    """customData dict of the asset's PARAMS: {key: {value, unit, confidence, source}} (strings for tuples)."""
    out = {}
    for k, p in PARAMS[asset].items():
        val = p.v
        if isinstance(val, (tuple, list)):
            val = Vt.DoubleArray([float(x) for x in val]) if all(isinstance(x, (int, float)) for x in val) else str(val)
        elif isinstance(val, dict):
            val = str(val)
        elif isinstance(val, bool):
            val = bool(val)
        out[k] = {"value": val, "unit": p.unit, "confidence": p.conf, "source": p.src}
    return out


# =========================================================================== common small parts
def hexnut(af, h, c, axis="z"):
    """Hex nut/bolt head (across flats af) as a 6-segment cylinder."""
    r = af / 2 / math.cos(math.pi / 6)
    return cyl(r, h, c, axis, seg=6)


def button_head(d, h, c, axis="z", up=1):
    """Button-head screw: low dome."""
    r = d / 2
    prof = [(0, 0), (r, 0), (r, h * 0.35), (r * 0.75, h * 0.8), (r * 0.35, h), (0, h)]
    m = revolve(prof, seg=24)
    if up < 0:
        m = m.rotate((180, 0, 0))
    return orient(m, axis).translate(tuple(c))


def rounded_profile(rc, zc, hr, hz, rad, n=6):
    """Polygon (r, z) of a rounded rectangle centred (rc, zc) with half sizes (hr, hz) and corner radius rad."""
    pts = []
    for cx, cz, a0 in ((rc + hr - rad, zc - hz + rad, -90), (rc + hr - rad, zc + hz - rad, 0), (rc - hr + rad, zc + hz - rad, 90), (rc - hr + rad, zc - hz + rad, 180)):
        for k in range(n + 1):
            a = math.radians(a0 + 90 * k / n)
            pts.append((cx + rad * math.cos(a), cz + rad * math.sin(a)))
    return pts


# =========================================================================== lift base
def build_lift_base():
    L = "lift_base"
    FZ = pv(L, "floor_to_plate_top")
    x0, x1 = pv(L, "base_plate_x")
    hy = pv(L, "base_plate_half_y")
    t = pv(L, "base_plate_t")
    stroke = pv(L, "stroke")
    hmin, hmax, hdef = pv(L, "height_min"), pv(L, "height_max"), pv(L, "height_default")
    off_def = hdef - hmin  # lift translate at the default height
    a = Asset(L, "Anvil Wheeled Lift Base (ACC-LIFTBASE), parametric model (assets/kit/tools/build_kit.py). "
                 "Origin = floor under the column axis, +X = robot forward, Z up. Static collider; see README.")
    st = a.stage

    # ---------------- base plate (brushed aluminium) + fasteners
    cxp = (x0 + x1) / 2
    plate = slab(x1 - x0, 2 * hy, t, pv(L, "base_plate_corner_r"), 0.0008, (cxp, 0, FZ - t / 2))
    a.add("visual/base_plate", "brushed_aluminium", plate, 30)

    # ---------------- casters (4): mount plate, swivel, fork, wheel, brake
    ins = pv(L, "caster_inset")
    wd, ww = pv(L, "caster_wheel_d"), pv(L, "caster_wheel_w")
    wr = wd / 2
    lead = pv(L, "caster_swivel_lead")
    mpx, mpy, mpt = pv(L, "caster_mount_plate")
    zt = FZ - t  # underside of base plate (0.096)
    caster_pts = [(x, y) for x in (x0 + ins, x1 - ins) for y in (-(hy - ins), hy - ins)]
    for i, (cx, cy) in enumerate(caster_pts):
        sgn = 1.0 if cx < cxp else -1.0  # wheels trail toward the plate centre
        wx = cx + sgn * lead
        zp = zt - mpt / 2
        a.add("visual/caster_metal", "zinc_plated", slab(mpx, mpy, mpt, 0.004, 0.0004, (cx, cy, zp)), 30)
        # 4 bolts through plate (heads on top of base plate) + nuts below
        for bx in (-1, 1):
            for by in (-1, 1):
                px, py = cx + bx * (mpx / 2 - 0.008), cy + by * (mpy / 2 - 0.008)
                a.add("visual/fasteners", "stainless", button_head(0.010, 0.0035, (px, py, FZ)), 40)
                a.add("visual/caster_metal", "zinc_plated", hexnut(0.010, 0.005, (px, py, zt - mpt - 0.0025)), 10)
        # swivel race (two stacked discs) + king pin
        a.add("visual/caster_metal", "zinc_plated", cyl(0.025, 0.004, (cx, cy, zt - mpt - 0.002)), 40)
        a.add("visual/caster_metal", "zinc_plated", cyl(0.023, 0.003, (cx, cy, zt - mpt - 0.0055)), 40)
        ztop = zt - mpt - 0.007  # fork bridge top
        bridge = slab(0.044, ww + 0.012, 0.003, 0.006, 0.0, (cx + sgn * 0.004, cy, ztop - 0.0015))
        a.add("visual/caster_metal", "zinc_plated", bridge, 30)
        # fork side plates (hull of a strip under the bridge and a disc at the axle)
        for s in (-1, 1):
            yy = cy + s * (ww / 2 + 0.0045)
            top = box(0.040, 0.0028, 0.002, (cx + sgn * 0.004, yy, ztop - 0.004))
            boss = cyl(0.011, 0.0028, (wx, yy, wr), "y", 32)
            a.add("visual/caster_metal", "zinc_plated", M.batch_hull([top, boss]), 30)
            a.add("visual/caster_metal", "zinc_plated", hexnut(0.011, 0.004, (wx, cy + s * (ww / 2 + 0.008), wr), "y"), 10)
        # wheel: rubber tyre + grey hub
        tyre = revolve(rounded_profile(wr - 0.0075, 0.0, 0.0075, ww / 2, 0.0055), (wx, cy, wr), "y", 64)
        a.add("visual/caster_wheels", "black_rubber", tyre, 40)
        hub = revolve([(0.004, -ww / 2 + 0.002), (wr - 0.014, -ww / 2 + 0.002), (wr - 0.0145, ww / 2 - 0.002), (0.004, ww / 2 - 0.002)], (wx, cy, wr), "y", 48)
        a.add("visual/caster_hubs", "grey_plastic", hub, 40)
        a.add("visual/caster_metal", "zinc_plated", cyl(0.004, ww + 0.02, (wx, cy, wr), "y", 16), 40)
        # total-lock brake pedal over the wheel (on the swivel side)
        pedal_x = cx - sgn * 0.022
        lever = box(0.030, 0.012, 0.0025, (0, 0, 0)).rotate((0, sgn * 18, 0)).translate((pedal_x, cy, ztop - 0.012))
        a.add("visual/caster_metal", "zinc_plated", lever, 30)
        pad = rbox(0.022, 0.020, 0.006, 0.002, (0, 0, 0)).rotate((0, sgn * 18, 0)).translate((pedal_x - sgn * 0.010, cy, ztop - 0.012))
        a.add("visual/caster_pedals", "black_plastic", pad, 35)

    # ---------------- leveling feet (2): pad + stud + nuts, pads retracted above the floor
    pd = pv(L, "leveling_foot_pad_d")
    clr = pv(L, "leveling_foot_clearance")
    for fx in pv(L, "leveling_foot_x"):
        a.add("visual/leveling_pads", "black_rubber", cyl(pd / 2, 0.004, (fx, 0, clr + 0.002), seg=48), 40)
        cup = revolve([(0, 0), (pd / 2 - 0.002, 0), (pd / 2 - 0.004, 0.006), (0.012, 0.010), (0, 0.010)], (fx, 0, clr + 0.004), "z", 48)
        a.add("visual/leveling_metal", "zinc_plated", cup, 40)
        a.add("visual/leveling_metal", "zinc_plated", cyl(0.006, FZ + 0.012 - (clr + 0.014), (fx, 0, (FZ + 0.012 + clr + 0.014) / 2), seg=24), 40)
        a.add("visual/leveling_metal", "zinc_plated", hexnut(0.019, 0.010, (fx, 0, clr + 0.019)), 10)
        a.add("visual/leveling_metal", "zinc_plated", hexnut(0.019, 0.006, (fx, 0, zt - 0.003)), 10)
        a.add("visual/leveling_metal", "zinc_plated", hexnut(0.019, 0.006, (fx, 0, FZ + 0.003)), 10)

    # ---------------- column: white foot flange, outer tube with grooves, grey collar
    fsx, fsy, fst = pv(L, "flange_size")
    a.add("visual/flange", "white_powdercoat", slab(fsx, fsy, fst, 0.006, 0.001, (0, 0, FZ + fst / 2)), 30)
    for bx in (-1, 1):
        for by in (-1, 1):
            a.add("visual/fasteners", "stainless", button_head(0.012, 0.004, (bx * (fsx / 2 - 0.012), by * (fsy / 2 - 0.012), FZ + fst)), 40)
    oc = pv(L, "outer_col_size")
    oz0, oz1 = pv(L, "outer_col_z")
    zc0, zc1 = FZ + fst, FZ + oz1
    outer = rrect(oc, oc, pv(L, "outer_col_corner_r")).extrude(zc1 - zc0).translate((0, 0, zc0))
    grooves = []
    for g in (-0.070, 0.070):
        for ax in ("x", "y"):
            for s in (-1, 1):
                if ax == "x":
                    grooves.append(box(0.004, 0.0035, zc1 - zc0 + 0.01, (s * oc / 2, g, (zc0 + zc1) / 2)))
                else:
                    grooves.append(box(0.0035, 0.004, zc1 - zc0 + 0.01, (g, s * oc / 2, (zc0 + zc1) / 2)))
    outer = outer - union(grooves)
    a.add("visual/column_outer", "anodised_aluminium", outer, 30)
    ch = pv(L, "collar_h")
    ic = pv(L, "inner_col_size")
    collar = slab(oc + 0.004, oc + 0.004, ch, 0.012, 0.0015, (0, 0, zc1 + ch / 2 - 0.004)) - box(ic + 0.004, ic + 0.004, ch * 2, (0, 0, zc1))
    a.add("visual/column_collar", "grey_plastic", collar, 30)

    # ---------------- moving stage: Xform `lift` (translate Z = stroke offset from the fully retracted height)
    lift = a.xform("lift", doc="Moving stage of the lifting column. xformOp:translate Z = stroke offset above the fully "
                                "retracted position, 0 .. 0.30 m (set by variantSet 'height' or by the user). Children are "
                                "modelled at the retracted (min) height.")
    lx = UsdGeom.Xformable(lift)
    lx.ClearXformOpOrder()
    lift_op = lx.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble)  # value authored only inside the variants
    top_t = pv(L, "top_plate_t")
    top_min = hmin  # top plate surface above floor, retracted
    vis_from_min = FZ + pv(L, "inner_col_visible_from_mid") - (hdef - hmin)  # inner bottom at retracted (root)
    inner = rrect(ic, ic, 0.006).extrude(top_min - top_t - vis_from_min).translate((0, 0, vis_from_min))
    ig = []
    for g in (-0.035, 0.035):
        for s in (-1, 1):
            ig.append(box(0.003, 0.0025, 2.0, (s * ic / 2, g, 0.5)))
            ig.append(box(0.0025, 0.003, 2.0, (g, s * ic / 2, 0.5)))
    inner = inner - union(ig)
    a.add("lift/visual/column_inner", "anodised_light", inner, 30)
    a.add("lift/visual/column_inner", "anodised_light", slab(ic + 0.012, ic + 0.012, 0.006, 0.006, 0.001, (0, 0, top_min - top_t - 0.003)), 30)
    tx0, tx1 = pv(L, "top_plate_x")
    thy = pv(L, "top_plate_half_y")
    top = slab(tx1 - tx0, 2 * thy, top_t, 0.010, 0.0008, ((tx0 + tx1) / 2, 0, top_min - top_t / 2))
    cw, cl = pv(L, "top_plate_cutout")
    cuts = [rrect(cl, cw, 0.004).extrude(0.05).translate((tx0 + 0.035, y, top_min - 0.02)) for y in (-0.085, 0.0, 0.085)]
    top = top - union(cuts)
    a.add("lift/visual/top_plate", "brushed_aluminium", top, 30)
    for bx in (-1, 1):
        for by in (-1, 1):
            a.add("lift/visual/fasteners", "stainless", cyl(0.0055, 0.0004, (bx * 0.040, by * 0.040, top_min + 0.0002), seg=24), 40)
    a.xform("lift/top_mount", t=(0, 0, top_min),
            doc="Top surface of the top plate on the column axis. The bimanual bracket origin attaches here "
                "(+X = robot forward, Z up). World height = lift translate Z + 0.542 m.")

    # ---------------- collision (static)
    a.coll_box("collision/base_plate", (x1 - x0, 2 * hy, t), (cxp, 0, FZ - t / 2), phys="aluminium")
    a.coll_box("collision/flange", (fsx, fsy, fst), (0, 0, FZ + fst / 2))
    a.coll_box("collision/column_outer", (oc, oc, zc1 + ch - 0.004 - zc0), (0, 0, (zc0 + zc1 + ch - 0.004) / 2), phys="aluminium")
    for i, (cx, cy) in enumerate(caster_pts):
        sgn = 1.0 if cx < cxp else -1.0
        wx = cx + sgn * lead
        x_lo, x_hi = min(wx - wr, cx - mpx / 2), max(wx + wr, cx + mpx / 2)
        a.coll_box(f"collision/caster_{i}", (x_hi - x_lo, max(ww + 0.016, mpy), zt), ((x_lo + x_hi) / 2, cy, zt / 2), phys="rubber")
    a.coll_box("lift/collision/column_inner", (ic, ic, top_min - top_t - vis_from_min), (0, 0, (top_min - top_t + vis_from_min) / 2), phys="aluminium")
    a.coll_box("lift/collision/top_plate", (tx1 - tx0, 2 * thy, top_t), ((tx0 + tx1) / 2, 0, top_min - top_t / 2), phys="aluminium")

    # ---------------- devbox mount (on the base plate behind the column)
    dmx, dmy = pv(L, "devbox_mount_xy")
    a.xform("devbox_mount", t=(dmx, dmy, FZ), q=quat_z(pv(L, "devbox_mount_yaw_deg")),
            doc="Devbox 2.0 stands here: reference devbox.usda (origin = bottom centre, +X front) under/at this frame. "
                "On the base plate top behind the column; Devbox front faces -Y, its screen faces -X (outward).")

    # ---------------- root: mass (for opt-in dynamics), customData, height variants
    root = a.root
    mass = pv(L, "mass")
    set_mass(root, mass, (-0.03, 0.0, 0.26), box_inertia(mass, 0.50, 0.38, 0.60))
    root.SetCustomData({
        "liftHeightMin": hmin, "liftHeightMax": hmax, "liftHeightDefault": hdef, "strokeAxis": "Z",
        "stroke_m": stroke, "liftPrim": "lift", "liftTranslateRange": Vt.DoubleArray([0.0, stroke]),
        "liftTranslateDefault": off_def,
        "topMount": f"/{L}/lift/top_mount", "devboxMount": f"/{L}/devbox_mount",
        "liftFrameZ0AboveFloor": FZ,
        "mass_kg": mass, "mass_kg_shop": pv(L, "mass_shop"), "payload_kg": pv(L, "payload"), "wheelsPowered": False,
        "physics": "Static collider by default (no RigidBodyAPI). MassAPI (21.7 kg, docs; shop says 18 kg) is authored for anyone "
                   "who applies UsdPhysics.RigidBodyAPI to /lift_base to make it dynamic. Caster wheels are not jointed.",
        "params": params_custom(L),
    })
    vs = root.GetVariantSets().AddVariantSet("height")
    for name, h in (("min", hmin), ("mid", hdef), ("max", hmax)):
        vs.AddVariant(name)
        vs.SetVariantSelection(name)
        with vs.GetVariantEditContext():
            lift_op.GetAttr().Set(Gf.Vec3d(0.0, 0.0, h - hmin))
    vs.SetVariantSelection("mid")
    return a.save()


# =========================================================================== devbox
def rect_port(a, prefix, c, w, h, depth, tongue, facing=1, shell="nickel"):
    """Rectangular connector on a face whose outward normal is facing*X: shell frame + dark interior + tongue."""
    x, y, z = c
    facing = 1 if x > 0 else -1
    t = 0.0005
    outer = box(depth, w, h, (x - facing * depth / 2 + facing * 0.0006, y, z))
    inner = box(depth, w - 2 * t, h - 2 * t, (x + facing * 0.0002 - facing * depth / 2 + facing * 0.0006, y, z))
    a.add(f"{prefix}/port_shells", shell, outer - inner, 30)
    a.add(f"{prefix}/port_dark", "port_dark", box(0.0005, w - 2 * t, h - 2 * t, (x - facing * (depth - 0.0008), y, z)), 30)
    if tongue:
        a.add(f"{prefix}/port_{tongue}", tongue, box(depth * 0.7, (w - 2 * t) * 0.75, (h - 2 * t) * 0.3, (x - facing * depth * 0.42, y, z - (h - 2 * t) * 0.18)), 30)


def hole_grid(xface, y0, y1, z0, z1, pitch_y, pitch_z, shape, depth, facing=1, stagger=False):
    """Array of hole cutters on a face at x = xface (normal facing*X). shape = ('rect', w, h) | ('circ', r)."""
    cut = []
    ny = int(round((y1 - y0) / pitch_y)) + 1
    nz = int(round((z1 - z0) / pitch_z)) + 1
    for j in range(nz):
        z = z0 + j * pitch_z
        off = pitch_y / 2 if (stagger and j % 2) else 0.0
        for i in range(ny):
            y = y0 + i * pitch_y + off
            if y > y1 + 1e-9:
                continue
            if shape[0] == "rect":
                cut.append(box(depth * 2, shape[1], shape[2], (xface, y, z)))
            else:
                cut.append(cyl(shape[1], depth * 2, (xface, y, z), "x", 12))
    return cut


def build_devbox():
    D = "devbox"
    BX, BY, BH = pv(D, "body")
    FH = pv(D, "foot")[1]
    z0, z1 = FH, FH + BH
    xf_, xr = BX / 2, -BX / 2
    a = Asset(D, "Anvil Devbox 2.0 tower, parametric model (assets/kit/tools/build_kit.py). "
                 "Origin = bottom centre (floor contact), +X = front face, Z up. Rigid body, 10 kg.")
    ss = pv(D, "screen_side")

    def uy_front(u):  # u from the viewer's left edge when facing the front
        return -BY / 2 + u

    def uy_rear(u):  # u from the viewer's left edge when facing the rear
        return BY / 2 - u

    body = rbox(BX, BY, BH, pv(D, "edge_r"), (0, 0, (z0 + z1) / 2), 12)
    cut = []
    # ---- front: bay recesses, vent strip, grille, port/switch recesses
    bw, bh = pv(D, "bay_cover")
    bay_z = [z1 - 0.013 - bh / 2, z1 - 0.013 - bh / 2 - (bh + 0.006)]
    for bz in bay_z:
        cut.append(box(0.006, bw + 0.003, bh + 0.003, (xf_, 0, bz)))
    cut += hole_grid(xf_, -0.058, 0.058, z1 - 0.122, z1 - 0.110, 0.0036, 0.004, ("circ", 0.0011), 0.003, stagger=True)
    cut += hole_grid(xf_, -0.060, 0.060, z0 + 0.022, z0 + 0.128, 0.0042, 0.0135, ("rect", 0.0019, 0.0105), 0.003)
    cut.append(box(0.010, 0.0138, 0.0125, (xf_, uy_front(0.070), z0 + 0.163)))  # USB-A stack recess
    cut.append(box(0.010, 0.0135, 0.0205, (xf_, uy_front(0.128), z0 + 0.163)))  # rocker bezel recess
    # ---- rear: I/O recess, chassis vent, PSU, PCIe opening, robot panel
    io_w, io_h = pv(D, "rear_io_shield")
    io_u0, io_z0 = 0.011, z0 + 0.157
    cut.append(box(0.008, io_w, io_h, (xr, uy_rear(io_u0 + io_w / 2), io_z0 + io_h / 2)))
    cut += hole_grid(xr, uy_rear(0.087), uy_rear(0.060), z0 + 0.176, z0 + 0.318, 0.0036, 0.0036, ("rect", 0.0026, 0.0026), 0.003)
    cut.append(box(0.012, 0.110, 0.132, (xr, uy_rear(0.068), z0 + 0.088)))  # PCIe slot opening
    body = body - union(cut)
    a.add("visual/body", "black_textured_steel", body, 30)

    # front parts
    for bz in bay_z:
        cover = rbox(0.004, bw, bh, 0.0012, (xf_ - 0.0015, 0, bz), 8)
        cover = cover - box(0.004, bw - 0.012, 0.0012, (xf_ + 0.001, 0, bz - bh * 0.18))  # eject groove
        a.add("visual/front_covers", "black_plastic", cover, 30)
    for k, zz in enumerate((z0 + 0.157, z0 + 0.169)):
        rect_port(a, "visual/front", (xf_, uy_front(0.070), zz), 0.0128, 0.0055, 0.008, "black_plastic")
    a.add("visual/front/switch", "black_plastic", rbox(0.004, 0.0135, 0.0205, 0.001, (xf_ - 0.002, uy_front(0.128), z0 + 0.163), 6), 30)
    rock = rbox(0.006, 0.0105, 0.016, 0.0012, (0, 0, 0), 6).rotate((0, 8, 0))
    a.add("visual/front/rocker", "black_plastic_gloss", rock.translate((xf_ + 0.0005, uy_front(0.128), z0 + 0.163)), 30)
    a.add("visual/front/buttons", "stainless", cyl(0.0042, 0.002, (xf_ + 0.0008, uy_front(0.030), z0 + 0.163), "x", 32), 40)
    a.add("visual/front/led_green", "led_green", cyl(0.0050, 0.0012, (xf_ + 0.0002, uy_front(0.030), z0 + 0.163), "x", 32) - cyl(0.0043, 0.01, (xf_, uy_front(0.030), z0 + 0.163), "x", 32), 40)
    a.add("visual/front/buttons", "stainless", cyl(0.0022, 0.0015, (xf_ + 0.0006, uy_front(0.045), z0 + 0.163), "x", 24), 40)
    a.add("visual/front/led_red", "led_red", cyl(0.0016, 0.0016, (xf_ + 0.0007, uy_front(0.103), z0 + 0.163), "x", 16), 40)
    a.add("visual/front/led_green", "led_green", cyl(0.0016, 0.0016, (xf_ + 0.0007, uy_front(0.103), z0 + 0.175), "x", 16), 40)

    # rear: I/O shield + ports
    sh = box(0.001, io_w, io_h, (xr + 0.0025, uy_rear(io_u0 + io_w / 2), io_z0 + io_h / 2))
    a.add("visual/rear/io_shield", "pcie_steel", sh, 30)
    xs = xr + 0.002  # shield face (recessed 2 mm)
    for u in (0.023, 0.034):
        rect_port(a, "visual/rear", (xs, uy_rear(u), z0 + 0.301), 0.0058, 0.0128, 0.007, "black_plastic")
    a.add("visual/rear/ps2", "black_plastic", cyl(0.0045, 0.003, (xs - 0.0005, uy_rear(0.046), z0 + 0.301), "x", 32), 40)
    rect_port(a, "visual/rear", (xs, uy_rear(0.027), z0 + 0.272), 0.0090, 0.0170, 0.006, None)  # VGA
    rect_port(a, "visual/rear", (xs, uy_rear(0.046), z0 + 0.272), 0.0080, 0.0170, 0.006, None)  # COM
    rect_port(a, "visual/rear", (xs, uy_rear(0.027), z0 + 0.240), 0.0055, 0.0150, 0.007, "black_plastic")  # HDMI
    rect_port(a, "visual/rear", (xs, uy_rear(0.045), z0 + 0.240), 0.0055, 0.0165, 0.007, "black_plastic")  # DP
    for u in (0.019, 0.028, 0.037, 0.046):
        rect_port(a, "visual/rear", (xs, uy_rear(u), z0 + 0.214), 0.0058, 0.0128, 0.007, "black_plastic")
    for zz in (0.191, 0.173):
        for u in (0.021, 0.031):
            rect_port(a, "visual/rear", (xs, uy_rear(u), z0 + zz), 0.0058, 0.0128, 0.007, "usb3_blue")
        rect_port(a, "visual/rear", (xs, uy_rear(0.046), z0 + zz), 0.0140, 0.0130, 0.010, None)  # RJ45
    for u in (0.022, 0.034, 0.046):
        a.add("visual/rear/audio", "black_plastic", tube(0.0035, 0.0018, 0.003, (xs - 0.0005, uy_rear(u), z0 + 0.163), "x", 24), 40)
    # PSU face plate with honeycomb fan grille, IEC inlet and switch
    pw, ph = pv(D, "rear_psu_face")
    pu0, pz0 = 0.093, z0 + 0.174
    pcy, pcz = uy_rear(pu0 + pw / 2), pz0 + ph / 2
    psu = rbox(0.002, pw, ph, 0.0006, (xr - 0.001, pcy, pcz), 6)
    fan_c = (uy_rear(0.137), z0 + 0.218)
    fan = [c for c in hole_grid(xr - 0.001, fan_c[0] - 0.038, fan_c[0] + 0.038, fan_c[1] - 0.038, fan_c[1] + 0.038, 0.0052, 0.0045, ("circ", 0.0021), 0.002, stagger=True)]
    fan = [c for c in fan if (np.hypot(c.bounding_box()[1] + 0.0021 - fan_c[0], c.bounding_box()[2] + 0.0021 - fan_c[1]) < 0.036)]
    psu = psu - union(fan + [box(0.006, 0.0275, 0.0205, (xr - 0.002, uy_rear(0.131), z0 + 0.288)), box(0.006, 0.0125, 0.021, (xr - 0.002, uy_rear(0.155), z0 + 0.287))])
    a.add("visual/rear/psu", "black_textured_steel", psu, 30)
    for (u, zz) in ((0.131, 0.288),):
        a.add("visual/rear/iec", "black_plastic", box(0.004, 0.0275, 0.0205, (xr + 0.0005, uy_rear(u), z0 + zz)) - box(0.006, 0.0225, 0.0155, (xr - 0.002, uy_rear(u), z0 + zz)), 30)
        for dy, dz in ((-0.007, -0.002), (0.007, -0.002), (0.0, 0.004)):
            a.add("visual/rear/pins", "nickel", box(0.004, 0.0016, 0.004, (xr + 0.001, uy_rear(u) + dy, z0 + zz + dz)), 30)
    a.add("visual/rear/psu_switch", "black_plastic_gloss", rbox(0.005, 0.0105, 0.018, 0.001, (0, 0, 0), 6).rotate((-8, 0, 0)).translate((xr - 0.0015, uy_rear(0.155), z0 + 0.287)), 30)
    # PCIe brackets (7 slots) + camera USB card + CAN card connectors
    zc_list = [0.030, 0.048, 0.066, 0.083, 0.101, 0.118, 0.136]
    a.add("visual/rear/pcie_back", "port_dark", box(0.002, 0.108, 0.130, (xr + 0.005, uy_rear(0.068), z0 + 0.088)), 30)
    for k, zc in enumerate(zc_list):
        br = box(0.0012, 0.094, 0.0172, (xr - 0.0004, uy_rear(0.071), z0 + zc))
        if k not in (4, 6):  # vented blanks
            br = br - union([box(0.004, 0.0035, 0.0012, (xr, uy_rear(0.030 + 0.0068 * i), z0 + zc)) for i in range(11)])
        a.add("visual/rear/pcie_brackets", "pcie_steel", br, 30)
    for u in (0.038, 0.050, 0.061, 0.072):
        rect_port(a, "visual/rear", (xr - 0.001, uy_rear(u), z0 + 0.101), 0.0058, 0.0128, 0.008, "usb3_blue")
    for u in (0.035, 0.047, 0.059, 0.071):
        a.add("visual/rear/can_jst", "white_plastic", box(0.006, 0.0085, 0.0065, (xr - 0.003, uy_rear(u), z0 + 0.136)), 30)
    # robot panel: 4 XT30-style ports (2+2), red robot-power rocker, IEC inlet
    a.add("visual/rear/robot_panel", "black_textured_steel", rbox(0.0015, 0.040, 0.118, 0.0005, (xr - 0.0006, uy_rear(0.150), z0 + 0.064), 6), 30)
    pu, pz = pv(D, "rear_robot_ports_uz")
    for du in (-0.007, 0.007):
        for dz in (-0.011, 0.011):
            body_p = rbox(0.005, 0.0085, 0.0135, 0.001, (xr - 0.0035, uy_rear(pu + du), z0 + pz + dz), 6)
            body_p = body_p - union([box(0.004, 0.0028, 0.0045, (xr - 0.006, uy_rear(pu + du), z0 + pz + dz + sz)) for sz in (-0.0032, 0.0032)])
            a.add("visual/rear/robot_ports", "black_plastic", body_p, 30)
    su, sz_ = pv(D, "rear_robot_switch_uz")
    swb, swh = pv(D, "rear_robot_switch")
    bez = rbox(0.004, swb, swh, 0.0012, (xr - 0.002, uy_rear(su), z0 + sz_), 6) - box(0.006, swb - 0.005, swh - 0.005, (xr - 0.004, uy_rear(su), z0 + sz_))
    a.add("visual/rear/robot_switch_bezel", "black_plastic", bez, 30)
    rr = rbox(0.008, swb - 0.0055, swh - 0.0055, 0.0015, (0, 0, 0), 8).rotate((0, -8, 0)).translate((xr - 0.003, uy_rear(su), z0 + sz_))
    a.add("visual/rear/robot_switch", "red_switch", rr, 30)
    a.add("visual/rear/iec", "black_plastic", box(0.004, 0.0275, 0.0205, (xr - 0.0015, uy_rear(su), z0 + 0.021)) - box(0.006, 0.0225, 0.0155, (xr - 0.004, uy_rear(su), z0 + 0.021)), 30)
    for dy, dz in ((-0.007, -0.002), (0.007, -0.002), (0.0, 0.004)):
        a.add("visual/rear/pins", "nickel", box(0.004, 0.0016, 0.004, (xr - 0.0005, uy_rear(su) + dy, z0 + 0.021 + dz)), 30)
    for (u, zz) in ((0.006, 0.010), (0.006, BH - 0.010), (BY - 0.006, 0.010), (BY - 0.006, BH - 0.010)):
        a.add("visual/rear/screws", "stainless", button_head(0.007, 0.0025, (xr, uy_rear(u), z0 + zz), "x", -1), 40)

    # ---- touchscreen on the side panel (screen_side * Y)
    sbx, sbz, sbt = pv(D, "screen_bezel")
    sax, saz = pv(D, "screen_active")
    sx0 = xr + pv(D, "screen_rear_gap")
    scx = sx0 + sbx / 2
    sz1 = z1 - pv(D, "screen_top_gap")
    scz = sz1 - sbz / 2
    ys = ss * (BY / 2 + sbt / 2)
    bezel = rbox(sbx, sbt, sbz, 0.003, (scx, ys, scz), 10)
    glass_z = sz1 - 0.012 - saz / 2
    win = box(sax + 0.006, 0.004, saz + 0.006, (scx, ss * (BY / 2 + sbt), glass_z))
    a.add("visual/screen_bezel", "black_plastic", bezel - win, 30)
    a.add("visual/screen_glass", "screen_glass", box(sax + 0.006, 0.0008, saz + 0.006, (scx, ss * (BY / 2 + sbt - 0.0012), glass_z)), 30)
    for k, (dy, w, h) in enumerate(((-0.0028, 0.0035, 0.0090), (0.0, 0.0035, 0.0090), (0.0028, 0.0042, 0.011))):
        zz = scz + 0.03 - k * 0.018
        a.add("visual/screen_ports", "port_dark", box(0.004, w, h, (sx0 + 0.0015, ys, zz)), 30)
    # ---- carry handle (black U) + rubber feet
    hl, hh, hd = pv(D, "handle")
    for px in (-hl / 2 + 0.012, hl / 2 - 0.012):
        a.add("visual/handle", "black_plastic", rbox(0.024, 0.026, hh - hd / 2 + 0.004, 0.004, (px, 0, z1 + (hh - hd / 2) / 2), 10), 35)
    grip = M.batch_hull([M.sphere(hd / 2, 32).translate((-hl / 2 + hd / 2, 0, z1 + hh - hd / 2)), M.sphere(hd / 2, 32).translate((hl / 2 - hd / 2, 0, z1 + hh - hd / 2))])
    a.add("visual/handle", "black_plastic", grip.scale((1, 1, 0.85)).translate((0, 0, (z1 + hh - hd / 2) * 0.15)), 35)
    fd = pv(D, "foot")[0]
    for fx in (-BX / 2 + 0.025, BX / 2 - 0.025):
        for fy in (-BY / 2 + 0.022, BY / 2 - 0.022):
            a.add("visual/feet", "black_rubber", cyl(fd / 2, FH + 0.001, (fx, fy, (FH + 0.001) / 2), seg=32), 40)

    # ---- physics: one box (body + screen + feet), rigid body, 10 kg
    y_lo, y_hi = (-BY / 2 - sbt, BY / 2) if ss < 0 else (-BY / 2, BY / 2 + sbt)
    a.coll_box("collision/body", (BX, y_hi - y_lo, z1), (0, (y_lo + y_hi) / 2, z1 / 2), phys="rubber")
    root = a.root
    UsdPhysics.RigidBodyAPI.Apply(root)
    m = pv(D, "mass")
    set_mass(root, m, (0, 0, z0 + pv(D, "com_z_frac") * BH), box_inertia(m, BX, BY, BH))
    root.SetCustomData({
        "mass_kg": m, "bodySize_m": Vt.DoubleArray([BX, BY, BH]), "screenSide": "-Y" if ss < 0 else "+Y",
        "frame": "origin = bottom centre (feet contact), +X = front face, +Y = device's own left, Z up",
        "screenNote": "13.3in touchscreen on the side panel that is on the LEFT when facing the front (img-5051) = -Y in this frame.",
        "params": params_custom(D),
    })
    return a.save()


# =========================================================================== camera module
CAM_ROWS_USD = [(0, -1, 0), (0, 0, 1), (-1, 0, 0)]   # USD camera axes (x right, y up, z back) in the module frame
CAM_ROWS_ROS = [(0, -1, 0), (0, 0, -1), (1, 0, 0)]   # ROS optical axes (x right, y down, z forward) in the module frame


def build_camera_module():
    C = "camera_module"
    hx, hy, hz = pv(C, "housing")
    lip = pv(C, "front_lip")
    fin_d, fin_n = pv(C, "rear_fins")
    b_od, b_id, b_len = pv(C, "boss")
    l_d, l_len = pv(C, "lens_barrel")
    a = Asset(C, "Anvil 60 FPS camera module (Sony IMX678), parametric model (assets/kit/tools/build_kit.py). "
                 "Origin = optical centre at the lens front, +X = optical axis, Z up. Child `camera` = UsdGeom.Camera "
                 "(looks along +X), child `optical` = ROS optical frame (z forward, x right, y down).")
    xb = -l_len          # boss front face
    xh = xb - b_len      # housing front face
    xr = xh - hx         # housing rear face
    # housing: stepped front plate + body + finned rear section
    front = slab(hy, hz, lip, 0.0032, 0.0007).rotate((0, 90, 0)).translate((xh - lip / 2, 0, 0))
    front = front - union([cyl(0.0006, 0.004, (xh, s * 0.0095, 0.0125), "x", 12) for s in (-1, 1)])  # two pin holes
    body = slab(hy - 0.0012, hz - 0.0012, hx - lip - fin_d, 0.0028, 0.0004).rotate((0, 90, 0)).translate((xh - lip - (hx - lip - fin_d) / 2, 0, 0))
    fins = slab(hy - 0.0012, hz - 0.0012, fin_d, 0.0028, 0.0004).rotate((0, 90, 0)).translate((xr + fin_d / 2, 0, 0))
    pitch = (hz - 0.004) / fin_n
    grooves = [box(fin_d * 2 - 0.001, hy, pitch * 0.45, (xr, 0, -hz / 2 + 0.002 + pitch * (k + 0.5) + pitch / 2)) for k in range(fin_n - 1)]
    fins = fins - union(grooves)
    a.add("visual/housing", "beadblast_aluminium", front, 30)
    a.add("visual/housing", "beadblast_aluminium", body, 30)
    a.add("visual/housing", "beadblast_aluminium", fins, 30)
    # M12 lens-holder boss (annulus) with a shallow chamfer
    boss = revolve([(b_id / 2, 0), (b_od / 2, 0), (b_od / 2, b_len - 0.0007), (b_od / 2 - 0.0007, b_len), (b_id / 2, b_len)], (xh, 0, 0), "x", 64)
    a.add("visual/boss", "beadblast_aluminium", boss, 35)
    # lens: M12 thread inside the bore, knurled black barrel, coated front element (apex at x = 0)
    a.add("visual/lens_barrel", "black_anodised", cyl(b_id / 2 - 0.0002, b_len, (xh + b_len / 2, 0, 0), "x", 48), 35)
    r = l_d / 2
    prof = [(0, 0), (r, 0)]
    nk = 6
    for k in range(nk):  # knurl rings over the rear 60 %
        z0 = 0.0005 + k * (l_len * 0.6 / nk)
        prof += [(r, z0), (r - 0.0004, z0 + 0.0003), (r - 0.0004, z0 + l_len * 0.6 / nk - 0.0003), (r, z0 + l_len * 0.6 / nk)]
    prof += [(r - 0.0008, l_len * 0.75), (r - 0.0008, l_len - 0.0012), (r - 0.0016, l_len - 0.0006), (0.0047, l_len - 0.0006), (0, l_len - 0.0006)]
    barrel = revolve(prof, (xb, 0, 0), "x", 64)
    a.add("visual/lens_barrel", "black_anodised", barrel, 35)
    R = 0.0080  # front element: spherical cap, apex at x = 0 (the module origin)
    dome = M.sphere(R, 64).translate((-R, 0, 0)) ^ box(0.0017, 0.02, 0.02, (-0.00085 + 0.00005, 0, 0))
    a.add("visual/lens_glass", "lens_glass", dome, 50)
    # screw-lock USB plug + cable stub on the back
    ux, uy, uz = pv(C, "usb_stub")
    plug = rbox(ux, uy, uz, 0.0015, (xr - ux / 2, 0, 0), 10)
    a.add("visual/usb_plug", "black_plastic", plug, 35)
    for s in (-1, 1):
        a.add("visual/usb_screws", "nickel", cyl(0.0022, 0.004, (xr - 0.002, s * (uy / 2 + 0.0024), 0), "x", 24), 40)
        a.add("visual/usb_screws", "nickel", cyl(0.0030, 0.007, (xr - 0.0065, s * (uy / 2 + 0.0024), 0), "x", 6), 10)
    relief = cyl(0.0042, 0.012, (xr - ux - 0.006, 0, 0), "x", 32, r2=0.0030)
    a.add("visual/usb_plug", "black_plastic", relief, 35)
    a.add("visual/usb_cable", "black_rubber", cyl(0.0024, 0.02, (xr - ux - 0.012 - 0.010, 0, 0), "x", 24), 40)

    # collision: one convex hull (housing + boss + lens + plug)
    hull_parts = [box(hx, hy, hz, (xh - hx / 2, 0, 0)), cyl(b_od / 2, b_len, (xh + b_len / 2, 0, 0), "x", 32),
                  cyl(l_d / 2, l_len, (xb + l_len / 2, 0, 0), "x", 32), box(ux + 0.006, uy + 0.010, uz, (xr - (ux + 0.006) / 2, 0, 0))]
    a.coll_hull("collision/hull", hull_parts, phys="aluminium")

    # camera + ROS optical frame
    ha = pv(C, "h_aperture_mm")
    va = ha * 9.0 / 16.0

    def f_h(hfov):
        return (ha / 2) / math.tan(math.radians(hfov) / 2)

    def f_v(vfov):
        return (va / 2) / math.tan(math.radians(vfov) / 2)

    f_std = f_h(pv(C, "std_hfov"))
    cam = UsdGeom.Camera.Define(a.stage, f"/{C}/camera")
    set_xf(cam.GetPrim(), (0, 0, 0), quat_from_rows(CAM_ROWS_USD))
    cam.CreateProjectionAttr(UsdGeom.Tokens.perspective)
    cam.CreateHorizontalApertureAttr(ha)
    cam.CreateVerticalApertureAttr(va)
    cam.CreateClippingRangeAttr(Gf.Vec2f(0.01, 50.0))
    cam.CreateFocusDistanceAttr(0.5)
    fl_attr = cam.GetFocalLengthAttr()  # value authored by the `lens` variants
    fpx = pv(C, "f_px_720p")
    cx, cy = pv(C, "c_px_720p")
    cam.GetPrim().SetCustomData({
        "sensor": "Sony IMX678-AAQR 1/1.8in, 2.0 um pixels, 3856x2176 active (recording 3840x2160)",
        "modes": Vt.StringArray(["1920x1080@60", "1280x720@60 (recommended)", "640x480@60", "3840x2160@30"]),
        "lenses": {
            "fisheye": {"dFOV_deg": 186.0, "hFOV_deg": 149.0, "vFOV_deg": 88.0, "model": "equidistant", "f_px_1280x720": fpx["fisheye"]},
            "pseudo_fisheye": {"dFOV_deg": 151.0, "hFOV_deg": 133.0, "vFOV_deg": 78.0, "model": "equidistant", "f_px_1280x720": fpx["pseudo_fisheye"]},
            "standard": {"dFOV_deg": 92.0, "hFOV_deg": 82.0, "vFOV_deg": 57.0, "model": "pinhole", "f_px_1280x720": fpx["standard"]},
        },
        "cx_px_1280x720": cx, "cy_px_1280x720": cy,
        "intrinsicsConfidence": "inferred (docs FOVs + Sony sensor geometry; calibrate the fitted lens)",
        "fisheyeNote": "Pinhole USD camera can't reproduce >180 deg; the fisheye/pseudo_fisheye variants set focalLength for "
                       "the vertical FOV (pinhole approximation) AND apply Isaac's OmniLensDistortionOpenCvFisheyeAPI with "
                       "k1..k4 = 0 (pure equidistant r = f*theta) at 1280x720 - verified present in Isaac Sim 6.2 and 6.1. "
                       "Render products should be 1280x720 for the fisheye variants.",
        "frames": "USD camera looks along its -Z = module +X; ROS optical frame = sibling prim `optical`",
    })
    a.xform("optical", t=(0, 0, 0), q=quat_from_rows(CAM_ROWS_ROS),
            doc="ROS optical frame (REP-103 camera optical): z forward (= module +X), x right (= module -Y), y down (= module -Z).")

    root = a.root
    m = pv(C, "mass")
    set_mass(root, m, (xh - hx / 2 - 0.002, 0, 0), box_inertia(m, hx + 0.02, hy, hz))
    root.SetCustomData({"mass_kg": m, "frame": "origin = optical centre at lens front; +X optical axis; Z up; Y left",
                        "opticalFrame": f"/{C}/optical", "camera": f"/{C}/camera", "params": params_custom(C)})
    # lens variants
    vs = root.GetVariantSets().AddVariantSet("lens")
    lens_f = {"standard": f_std, "pseudo_fisheye": f_v(pv(C, "pfe_vfov")), "fisheye": f_v(pv(C, "fe_vfov"))}
    for name, fl in lens_f.items():
        vs.AddVariant(name)
        vs.SetVariantSelection(name)
        with vs.GetVariantEditContext():
            fl_attr.Set(float(fl))
            if name != "standard":
                p = cam.GetPrim()
                p.AddAppliedSchema("OmniLensDistortionOpenCvFisheyeAPI")
                T = Sdf.ValueTypeNames
                p.CreateAttribute("omni:lensdistortion:model", T.Token, False).Set("opencvFisheye")
                for k, v in (("fx", fpx[name]), ("fy", fpx[name]), ("cx", cx), ("cy", cy), ("k1", 0.0), ("k2", 0.0), ("k3", 0.0), ("k4", 0.0)):
                    p.CreateAttribute(f"omni:lensdistortion:opencvFisheye:{k}", T.Float, False).Set(float(v))
                p.CreateAttribute("omni:lensdistortion:opencvFisheye:imageSize", T.Int2, False).Set(Gf.Vec2i(1280, 720))
    vs.SetVariantSelection("standard")
    # physics variants: dynamic (free rigid body, default) or static (no RigidBodyAPI: mount it inside another body)
    vp = root.GetVariantSets().AddVariantSet("physics")
    vp.AddVariant("dynamic")
    vp.AddVariant("static")
    vp.SetVariantSelection("dynamic")
    with vp.GetVariantEditContext():
        UsdPhysics.RigidBodyAPI.Apply(root)
    vp.SetVariantSelection("dynamic")
    return a.save(), lens_f


# =========================================================================== Quest 3S kit
def yz_slab(sy, sz, rc, th, x):
    """Rounded rectangle in the YZ plane (sy wide, sz tall), th thick along X, centred at x."""
    return rrect(sz, sy, rc, 40).extrude(th).translate((0, 0, -th / 2)).rotate((0, 90, 0)).translate((x, 0, 0))


def shift_parts(parts, z_floor=0.0):
    """Shift (path, mat, manifold) parts so the bbox is centred in XY and its bottom is at z_floor."""
    lo = np.min([m.bounding_box()[:3] for _, _, m in parts], axis=0)
    hi = np.max([m.bounding_box()[3:] for _, _, m in parts], axis=0)
    d = (-(lo[0] + hi[0]) / 2, -(lo[1] + hi[1]) / 2, z_floor - lo[2])
    return [(p, mt, m.translate(d)) for p, mt, m in parts], d, hi - lo


def headset_parts():
    D, W, H = pv("quest3s", "headset")
    zc = H / 2
    x_front, x_back = D / 2, -D / 2
    parts = []
    shell = M.batch_hull([yz_slab(W, H, 0.042, 0.001, -0.004), yz_slab(W, H, 0.042, 0.001, 0.036),
                          yz_slab(W - 0.014, H - 0.012, 0.036, 0.001, x_front - 0.007), yz_slab(W - 0.034, H - 0.026, 0.028, 0.001, x_front - 0.0005)])
    shell = shell.translate((0, 0, zc))
    pills, glass = [], []
    for sy in (-1, 1):
        for dy, dz in ((0.0, 0.009), (-0.0080, -0.0045), (0.0080, -0.0045)):
            c = (0.0, sy * 0.054 + dy, zc - 0.012 + dz)
            pr = pill(0.0068, 0.0092, 0.06, (x_front - 0.005, c[1], c[2]), "x")
            pills.append(pr)
            glass.append(pr ^ shell.translate((-0.0009, 0, 0)))
    shell = shell - union(pills)
    parts.append(("visual/shell", "white_plastic", shell))
    for g in glass:
        parts.append(("visual/sensors", "sensor_glass", g))
    # proximity sensor dot, top centre
    parts.append(("visual/sensors", "sensor_glass", cyl(0.0013, 0.012, (x_front - 0.004, 0, zc + 0.034), "x", 16) ^ shell.translate((0.0003, 0, 0))))
    # dark main body behind the white front shell
    body = M.batch_hull([yz_slab(W - 0.006, H - 0.004, 0.040, 0.001, -0.003), yz_slab(W - 0.016, H - 0.010, 0.036, 0.001, -0.032)]).translate((0, 0, zc))
    parts.append(("visual/body", "dark_grey_plastic", body))
    # facial interface ring with nose cut-out, lenses inside
    face = M.batch_hull([yz_slab(W - 0.022, H - 0.012, 0.034, 0.001, -0.032), yz_slab(W - 0.040, H - 0.016, 0.030, 0.001, x_back + 0.0005)]).translate((0, 0, zc))
    face = face - yz_slab(W - 0.070, H - 0.040, 0.020, 0.04, x_back).translate((0, 0, zc + 0.004))
    face = face - cyl(0.020, 0.08, (x_back + 0.02, 0, 0.0), "x", 40)
    parts.append(("visual/facial_interface", "facial_foam", face))
    for sy in (-1, 1):
        parts.append(("visual/lenses", "sensor_glass", cyl(0.0165, 0.002, (-0.036, sy * 0.032, zc + 0.006), "x", 48)))
    # head strap: side arms + rear semi-ellipse loop (visual only)
    Ls, Ws, Hs = pv("quest3s", "strap_loop")
    ys = W / 2 - 0.004
    arm_x0, arm_x1 = 0.004, -0.10
    t = 0.004
    zs = zc + 0.004
    for sy in (-1, 1):
        parts.append(("visual/strap", "strap_fabric", rbox(arm_x0 - arm_x1, t, Hs, 0.0015, ((arm_x0 + arm_x1) / 2, sy * (ys + t / 2), zs), 6)))
    a_ = arm_x1 - (x_back - Ls)  # semi-axis along X: from the arm ends to the back of the loop
    ell_o = CS.circle(1.0, 96).scale((a_, ys + t)).translate((arm_x1, 0))
    ell_i = CS.circle(1.0, 96).scale((a_ - t, ys)).translate((arm_x1, 0))
    loop = (ell_o - ell_i).extrude(Hs).translate((0, 0, zs - Hs / 2)) - box(0.4, 0.4, 0.1, (arm_x1 + 0.2, 0, zs))
    parts.append(("visual/strap", "strap_fabric", loop))
    # rear strap pad (wider back band)
    pad = (CS.circle(1.0, 96).scale((a_ + 0.002, ys + t + 0.002)) - CS.circle(1.0, 96).scale((a_ - 0.001, ys + 0.001))).translate((arm_x1, 0))
    pad = pad.extrude(Hs + 0.016).translate((0, 0, zs - (Hs + 0.016) / 2)) - box(0.4, 0.4, 0.2, (arm_x1 + 0.2 - (a_ * 0.55), 0, zs))
    parts.append(("visual/strap", "strap_fabric", pad))
    # side volume buttons / USB-C (small dark details)
    parts.append(("visual/details", "dark_grey_plastic", rbox(0.010, 0.003, 0.004, 0.001, (-0.012, -(W / 2 - 0.004), zc - 0.030), 6)))
    hull_src = [shell, body, face]
    return parts, hull_src


def controller_parts(side):
    """Touch Plus (ring-less), upright: +X forward (trigger side), Z up. side = +1 left hand, -1 right hand."""
    parts = []
    grip = M.batch_hull([M.sphere(0.0170, 48).translate((-0.016, 0, 0.018)), M.sphere(0.0195, 48).translate((-0.006, 0, 0.056)),
                         M.sphere(0.0180, 48).translate((0.006, 0, 0.084)), M.sphere(0.0165, 48).translate((0.013, 0, 0.096))]).scale((1, 0.86, 1))
    tilt = -38.0
    n = np.array([math.sin(math.radians(tilt)), 0, math.cos(math.radians(tilt))])      # face normal (up/back)
    e1 = np.array([math.cos(math.radians(tilt)), 0, -math.sin(math.radians(tilt))])    # in-face, forward/up
    e2 = np.array([0, 1.0, 0])
    hc = np.array([0.016, 0.0, 0.101])
    head = revolve(rounded_profile(0.0175, 0.0, 0.0175, 0.0105, 0.0085), (0, 0, 0), "z", 72).rotate((0, tilt, 0)).translate(tuple(hc))
    parts.append(("visual/shell", "white_plastic", grip))
    parts.append(("visual/shell", "white_plastic", head))

    def on_face(u1, u2, h):
        return tuple(hc + n * h + e1 * u1 + e2 * u2 * side)

    face = cyl(0.0305, 0.0016, (0, 0, 0), "z", 72).rotate((0, tilt, 0)).translate(on_face(0, 0, 0.0103))
    parts.append(("visual/face", "black_plastic", face))
    stick_base = cyl(0.0105, 0.0016, (0, 0, 0), "z", 48).rotate((0, tilt, 0)).translate(on_face(0.006, 0.005, 0.0115))
    parts.append(("visual/face", "black_plastic", stick_base))
    stem = cyl(0.0032, 0.007, (0, 0, 0), "z", 24).rotate((0, tilt, 0)).translate(on_face(0.006, 0.005, 0.0150))
    cap = revolve([(0, 0), (0.0085, 0), (0.0088, 0.0018), (0.0080, 0.0040), (0, 0.0030)], (0, 0, 0), "z", 48).rotate((0, tilt, 0)).translate(on_face(0.006, 0.005, 0.0180))
    parts.append(("visual/stick", "black_plastic", stem))
    parts.append(("visual/stick_cap", "dark_grey_plastic", cap))
    for u1, u2, r in ((-0.0105, 0.0085, 0.0045), (-0.0035, 0.0170, 0.0045), (-0.0165, -0.0045, 0.0028)):  # 2 face buttons + menu
        parts.append(("visual/buttons", "black_plastic_gloss", cyl(r, 0.0022, (0, 0, 0), "z", 32).rotate((0, tilt, 0)).translate(on_face(u1, u2, 0.0118))))
    trigger = M.batch_hull([M.sphere(0.0060, 24).translate((0.031, 0, 0.098)), M.sphere(0.0052, 24).translate((0.028, 0, 0.082)),
                            M.sphere(0.0045, 24).translate((0.022, 0, 0.071))])
    parts.append(("visual/triggers", "white_plastic_gloss", trigger))
    gripbtn = pill(0.009, 0.026, 0.006, (0, 0, 0), "y").translate((-0.004, -side * 0.0155, 0.058))
    parts.append(("visual/triggers", "white_plastic_gloss", gripbtn))
    # lanyard anchor
    parts.append(("visual/face", "black_plastic", cyl(0.003, 0.004, (-0.018, 0, 0.0025), "z", 16)))
    hull_src = [grip, head, trigger]
    return parts, hull_src


def adapter_parts():
    ax, ay, az = pv("quest3s", "adapter")
    body = rbox(ax, ay, az, 0.006, (0, 0, az / 2), 16)
    port = pill(0.0030, 0.0090, 0.012, (0, 0, 0), "x").rotate((90, 0, 0)).translate((ax / 2, 0, az / 2))
    body = body - port
    parts = [("visual/body", "white_plastic_gloss", body),
             ("visual/port", "port_dark", pill(0.0026, 0.0086, 0.002, (0, 0, 0), "x").rotate((90, 0, 0)).translate((ax / 2 - 0.005, 0, az / 2))),
             ("visual/port", "port_dark", box(0.004, 0.0066, 0.0007, (ax / 2 - 0.003, 0, az / 2)))]
    for s in (-1, 1):  # folded prong slots on the back
        parts.append(("visual/port", "port_dark", box(0.0012, 0.0026, 0.018, (-ax / 2 + 0.0005, s * 0.0063, az / 2))))
    return parts, [body]


def splitter_parts():
    sx, sy, sz = pv("quest3s", "splitter")
    body = rbox(sx, sy, sz, 0.004, (0, 0, sz / 2), 12)
    parts = [("visual/body", "black_plastic", body)]
    plug = pill(0.0025, 0.0083, 0.0065, (0, 0, 0), "x").rotate((90, 0, 0)).translate((sx / 2 + 0.003, 0, sz / 2))
    parts.append(("visual/plug", "nickel", plug))
    for s in (-1, 1):
        slot = pill(0.0028, 0.0088, 0.003, (0, 0, 0), "x").rotate((90, 0, 0)).translate((-sx / 2 - 0.0008, s * 0.006, sz / 2))
        parts.append(("visual/port", "port_dark", slot))
    return parts, [body, plug]


def controller_rest_tilt(grip, head):
    """Pitch (deg, about Y) at which the upright controller rests on both the grip end and the head rim, face up."""
    gv = np.asarray(grip.to_mesh().vert_properties)[:, :3]
    hv = np.asarray(head.to_mesh().vert_properties)[:, :3]
    best = None
    for th in np.arange(30.0, 120.0, 0.25):
        c, s_ = math.cos(math.radians(th)), math.sin(math.radians(th))
        zg = (-s_ * gv[:, 0] + c * gv[:, 2]).min()
        zh = (-s_ * hv[:, 0] + c * hv[:, 2]).min()
        if best is None or abs(zg - zh) < best[0]:
            best = (abs(zg - zh), th)
    return float(best[1])


def build_quest3s():
    Q = "quest3s"
    a = Asset(Q, "Meta Quest 3S teleop kit (headset, 2 Touch Plus controllers, 20 W USB-C adapter, USB-C PD splitter), "
                 "parametric model. Laid out on a virtual table at z = 0 (headset at the origin). Each child "
                 "is its own rigid body.")
    lay = pv(Q, "layout")
    items = {
        "headset": (headset_parts(), pv(Q, "headset_mass"), "plastic", None),
        "controller_left": (controller_parts(+1), pv(Q, "controller_mass"), "plastic", +1),
        "controller_right": (controller_parts(-1), pv(Q, "controller_mass"), "plastic", -1),
        "power_adapter": (adapter_parts(), pv(Q, "adapter_mass"), "plastic", None),
        "pd_splitter": (splitter_parts(), pv(Q, "splitter_mass"), "plastic", None),
    }
    report = {}
    for name, ((parts, hull_src), mass, phys, side) in items.items():
        organic = name.startswith("controller")
        if organic:  # controllers rest face-up on the grip end and the head rim (how a Touch controller lies)
            tilt = controller_rest_tilt(hull_src[0], hull_src[1])
            rot = lambda m: m.rotate((0, tilt, 0)).rotate((0, 0, -side * 25.0))  # noqa: E731
            parts = [(p, mt, rot(m)) for p, mt, m in parts]
            hull_src = [rot(m) for m in hull_src]
            report[f"{name}_rest_tilt_deg"] = round(tilt, 1)
        lo = np.min([m.bounding_box()[:3] for m in hull_src], axis=0)
        hi = np.max([m.bounding_box()[3:] for m in hull_src], axis=0)
        d = (-(lo[0] + hi[0]) / 2, -(lo[1] + hi[1]) / 2, -lo[2])
        if name == "headset":
            d = (0.0, 0.0, -lo[2])
        for p, mt, m in parts:
            a.add(f"{name}/{p}", mt, m.translate(d), 40 if organic else 35, flat_facets=not organic)
        hp, hmesh = a.coll_hull(f"{name}/collision/hull", [m.translate(d) for m in hull_src], phys=phys)
        x, y = lay[name]
        prim = a.stage.GetPrimAtPath(f"/{Q}/{name}")
        set_xf(prim, (x, y, 0.0))
        UsdPhysics.RigidBodyAPI.Apply(prim)
        com = hmesh.center_mass if hmesh.is_volume else hmesh.centroid
        ext = hmesh.extents
        set_mass(prim, mass, com, box_inertia(mass, *ext))
        report[name] = {"hull_extents_m": [float(e) for e in ext], "mass_kg": mass}
    a.root.SetCustomData({"layout": "virtual table surface at z = 0; headset at origin; strap loop extends to -X",
                          "params": params_custom(Q)})
    return a.save(), report


# =========================================================================== README parameter tables
def params_markdown():
    lines = []
    titles = {"lift_base": "Lift base (`usd/lift_base.usda`)", "devbox": "Devbox 2.0 (`usd/devbox.usda`)",
              "camera_module": "Camera module (`usd/camera_module.usda`)", "quest3s": "Quest 3S kit (`usd/quest3s.usda`)"}
    for asset, ps in PARAMS.items():
        lines += [f"#### {titles[asset]}", "", "| param | value | unit | confidence | source |", "|---|---|---|---|---|"]
        for k, p in ps.items():
            val = p.v
            if isinstance(val, float):
                val = f"{val:g}"
            elif isinstance(val, (tuple, list)):
                val = "(" + ", ".join(f"{x:g}" if isinstance(x, (int, float)) else str(x) for x in val) + ")"
            elif isinstance(val, dict):
                val = "; ".join(f"{kk}: {vv}" for kk, vv in val.items())
            lines.append(f"| `{k}` | {val} | {p.unit} | {p.conf} | {str(p.src).replace('|', '/')} |")
        lines.append("")
    return "\n".join(lines)


def update_readme():
    rd = KIT / "README.md"
    if not rd.exists():
        return False
    s = rd.read_text()
    a, b = "<!-- BEGIN PARAMS (generated by tools/build_kit.py) -->", "<!-- END PARAMS -->"
    if a not in s or b not in s:
        return False
    s = s.split(a)[0] + a + "\n\n" + params_markdown() + "\n" + b + s.split(b)[1]
    rd.write_text(s)
    return True


def main():
    USD_DIR.mkdir(parents=True, exist_ok=True)
    out = {}
    out["lift_base"] = build_lift_base()
    out["devbox"] = build_devbox()
    cam, lens_f = build_camera_module()
    out["camera_module"] = cam
    q, qrep = build_quest3s()
    out["quest3s"] = q
    for k, p in out.items():
        st = Usd.Stage.Open(str(p))
        rng = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render]).ComputeWorldBound(st.GetDefaultPrim()).ComputeAlignedRange()
        size_mb = p.stat().st_size / 1e6
        print(f"{k:14s} {p.relative_to(KIT)}  {size_mb:.2f} MB  bbox min {tuple(round(x, 4) for x in rng.GetMin())} max {tuple(round(x, 4) for x in rng.GetMax())}")
        assert size_mb < 5.0, f"{p} is {size_mb:.1f} MB (limit 5 MB) - switch to usdc"
    print("camera focal lengths (mm):", {k: round(v, 3) for k, v in lens_f.items()})
    print("quest items:", qrep)
    print("README params updated:", update_readme())


if __name__ == "__main__":
    main()
