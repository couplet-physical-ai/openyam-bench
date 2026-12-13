"""Render-only light rigs added on top of a stage (no physics). Lights aim down their local -Z like cameras.

hero: key (front-left high softbox) + fill (front-right, low, ~1/4) on the black anodized arms, a cool rim
behind the stream so the falling water catches highlights, and a warm low bounce from the table side.
Rim/bounce sources are invisible to camera rays (visibleInPrimaryRay = False).
"""
from pxr import Gf, Sdf, UsdGeom, UsdLux

from sim.fluids import usdbuild as ub

RIGS = {
    # metal3: true dark field. Diffuse surfaces (table, glass, arms) see light ~ radiance x area, a mirror sees
    # radiance only, so thin, very bright camera-invisible strips + almost no key = black room, crisp silver lines
    "metal3": [
        dict(name="key", pos=(1.00, -0.45, 1.20), aim=(0.52, 0.0, 0.92), w=0.30, h=0.30, intensity=250.0, temp=5200),
        dict(name="strip_cl", pos=(1.00, 0.28, 0.95), aim=(0.52, 0.035, 0.86), w=0.010, h=0.70, intensity=200000.0,
             temp=6200, camera_visible=False),
        dict(name="strip_cr", pos=(1.00, -0.22, 0.95), aim=(0.52, 0.035, 0.86), w=0.010, h=0.70, intensity=200000.0,
             temp=6200, camera_visible=False),
        dict(name="strip_top", pos=(0.62, 0.035, 1.40), aim=(0.52, 0.035, 0.85), w=0.60, h=0.010, intensity=250000.0,
             temp=6500, camera_visible=False),
        dict(name="horizon", pos=(0.10, 0.035, 0.86), aim=(0.52, 0.035, 0.80), w=0.70, h=0.010, intensity=150000.0,
             temp=6500, camera_visible=False),
        dict(name="card_back", pos=(0.15, 0.035, 1.03), aim=(0.52, 0.035, 0.80), w=0.50, h=0.015, intensity=200000.0,
             temp=6500, camera_visible=False),
        dict(name="card_back2", pos=(0.22, 0.035, 1.20), aim=(0.52, 0.035, 0.80), w=0.40, h=0.012, intensity=200000.0,
             temp=6500, camera_visible=False),
        dict(name="back", pos=(-0.30, 0.04, 1.55), aim=(0.52, 0.035, 0.90), w=0.50, h=0.50, intensity=60000.0,
             temp=6500, camera_visible=False),
        dict(name="back_l", pos=(-0.25, 0.45, 1.35), aim=(0.52, 0.04, 0.88), w=0.08, h=0.60, intensity=90000.0,
             temp=6000, camera_visible=False),
        dict(name="back_r", pos=(-0.25, -0.40, 1.35), aim=(0.52, 0.03, 0.90), w=0.08, h=0.60, intensity=90000.0,
             temp=6000, camera_visible=False),
    ],
    "metal4": [
        dict(name="key", pos=(1.00, -0.45, 1.20), aim=(0.52, 0.0, 0.92), w=0.30, h=0.30, intensity=250.0, temp=5200),
        dict(name="strip_cl", pos=(1.00, 0.28, 0.95), aim=(0.52, 0.035, 0.86), w=0.010, h=0.70, intensity=200000.0,
             temp=6200, camera_visible=False),
        dict(name="strip_cr", pos=(1.00, -0.22, 0.95), aim=(0.52, 0.035, 0.86), w=0.010, h=0.70, intensity=200000.0,
             temp=6200, camera_visible=False),
        dict(name="strip_top", pos=(0.62, 0.035, 1.40), aim=(0.52, 0.035, 0.85), w=0.60, h=0.010, intensity=250000.0,
             temp=6500, camera_visible=False),
        dict(name="horizon", pos=(0.10, 0.035, 0.86), aim=(0.52, 0.035, 0.80), w=0.70, h=0.010, intensity=150000.0,
             temp=6500, camera_visible=False),
        dict(name="card_back", pos=(0.15, 0.035, 1.03), aim=(0.52, 0.035, 0.80), w=0.50, h=0.015, intensity=200000.0,
             temp=6500, camera_visible=False),
        dict(name="card_back2", pos=(0.22, 0.035, 1.20), aim=(0.52, 0.035, 0.80), w=0.40, h=0.012, intensity=200000.0,
             temp=6500, camera_visible=False),
        dict(name="card_sky", pos=(0.20, 0.035, 1.05), aim=(0.52, 0.035, 0.80), w=0.50, h=0.30, intensity=12000.0,
             temp=6500, camera_visible=False),
        dict(name="card_front", pos=(0.95, 0.035, 1.20), aim=(0.52, 0.035, 0.85), w=0.40, h=0.25, intensity=6000.0,
             temp=6500, camera_visible=False),
        dict(name="back", pos=(-0.30, 0.04, 1.55), aim=(0.52, 0.035, 0.90), w=0.50, h=0.50, intensity=60000.0,
             temp=6500, camera_visible=False),
        dict(name="back_l", pos=(-0.25, 0.45, 1.35), aim=(0.52, 0.04, 0.88), w=0.08, h=0.60, intensity=90000.0,
             temp=6000, camera_visible=False),
        dict(name="back_r", pos=(-0.25, -0.40, 1.35), aim=(0.52, 0.03, 0.90), w=0.08, h=0.60, intensity=90000.0,
             temp=6000, camera_visible=False),
    ],
    "metal5": [
        dict(name="key", pos=(1.00, -0.45, 1.20), aim=(0.52, 0.0, 0.92), w=0.30, h=0.30, intensity=250.0, temp=5200),
        dict(name="strip_cl", pos=(1.00, 0.28, 0.95), aim=(0.52, 0.035, 0.86), w=0.010, h=0.70, intensity=100000.0,
             temp=6200, camera_visible=False),
        dict(name="strip_cr", pos=(1.00, -0.22, 0.95), aim=(0.52, 0.035, 0.86), w=0.010, h=0.70, intensity=100000.0,
             temp=6200, camera_visible=False),
        dict(name="strip_top", pos=(0.62, 0.035, 1.40), aim=(0.52, 0.035, 0.85), w=0.60, h=0.010, intensity=250000.0,
             temp=6500, camera_visible=False),
        dict(name="horizon", pos=(0.10, 0.035, 0.86), aim=(0.52, 0.035, 0.80), w=0.70, h=0.010, intensity=150000.0,
             temp=6500, camera_visible=False),
        dict(name="card_back", pos=(0.15, 0.035, 1.03), aim=(0.52, 0.035, 0.80), w=0.50, h=0.015, intensity=200000.0,
             temp=6500, camera_visible=False),
        dict(name="card_back2", pos=(0.22, 0.035, 1.20), aim=(0.52, 0.035, 0.80), w=0.40, h=0.012, intensity=200000.0,
             temp=6500, camera_visible=False),
        dict(name="card_sky", pos=(0.20, 0.035, 1.05), aim=(0.52, 0.035, 0.80), w=0.50, h=0.30, intensity=12000.0,
             temp=6500, camera_visible=False),
        dict(name="card_side", pos=(0.80, 0.45, 0.92), aim=(0.52, 0.035, 0.88), w=0.30, h=0.45, intensity=15000.0,
             temp=6500, camera_visible=False),
        dict(name="back", pos=(-0.30, 0.04, 1.55), aim=(0.52, 0.035, 0.90), w=0.50, h=0.50, intensity=60000.0,
             temp=6500, camera_visible=False),
        dict(name="back_l", pos=(-0.25, 0.45, 1.35), aim=(0.52, 0.04, 0.88), w=0.08, h=0.60, intensity=90000.0,
             temp=6000, camera_visible=False),
        dict(name="back_r", pos=(-0.25, -0.40, 1.35), aim=(0.52, 0.03, 0.90), w=0.08, h=0.60, intensity=90000.0,
             temp=6000, camera_visible=False),
    ],
    # chrome/liquid metal, dark field: a mirror reads as metal when it reflects a mostly dark room with a few
    # crisp bright shapes. Narrow strips (camera-invisible, still seen in reflections) draw hard highlight lines
    # down the stream and across the pools; a low strip behind the tumbler gives the pool a bright horizon line.
    "metal2": [
        dict(name="key", pos=(1.00, -0.45, 1.20), aim=(0.52, 0.0, 0.92), w=0.30, h=0.30, intensity=900.0, temp=5200),
        dict(name="fill", pos=(1.05, 0.50, 0.95), aim=(0.52, 0.04, 0.88), w=0.40, h=0.30, intensity=250.0, temp=5600),
        dict(name="strip_cl", pos=(1.00, 0.28, 0.95), aim=(0.52, 0.035, 0.86), w=0.035, h=0.70, intensity=40000.0,
             temp=6200, camera_visible=False),
        dict(name="strip_cr", pos=(1.00, -0.22, 0.95), aim=(0.52, 0.035, 0.86), w=0.035, h=0.70, intensity=40000.0,
             temp=6200, camera_visible=False),
        dict(name="strip_top", pos=(0.62, 0.035, 1.40), aim=(0.52, 0.035, 0.85), w=0.60, h=0.035, intensity=60000.0,
             temp=6500, camera_visible=False),
        dict(name="horizon", pos=(0.10, 0.035, 0.86), aim=(0.52, 0.035, 0.80), w=0.70, h=0.035, intensity=30000.0,
             temp=6500, camera_visible=False),
        dict(name="card_back", pos=(0.15, 0.035, 1.03), aim=(0.52, 0.035, 0.80), w=0.50, h=0.05, intensity=40000.0,
             temp=6500, camera_visible=False),
        dict(name="back", pos=(-0.30, 0.04, 1.55), aim=(0.52, 0.035, 0.90), w=0.50, h=0.50, intensity=90000.0,
             temp=6500, camera_visible=False),
        dict(name="back_l", pos=(-0.25, 0.45, 1.35), aim=(0.52, 0.04, 0.88), w=0.08, h=0.60, intensity=120000.0,
             temp=6000, camera_visible=False),
        dict(name="back_r", pos=(-0.25, -0.40, 1.35), aim=(0.52, 0.03, 0.90), w=0.08, h=0.60, intensity=120000.0,
             temp=6000, camera_visible=False),
    ],
    # liquid metal / chrome: a mirror only shows what it reflects, so add large soft cards on the camera side and
    # overhead (invisible to the camera) that the mercury surface and steel balls pick up as bright gradients
    "metal": [
        dict(name="key", pos=(1.00, -0.45, 1.20), aim=(0.52, 0.0, 0.92), w=0.30, h=0.30, intensity=1800.0, temp=5200),
        dict(name="fill", pos=(1.05, 0.50, 0.95), aim=(0.52, 0.04, 0.88), w=0.40, h=0.30, intensity=500.0, temp=5600),
        dict(name="card_front", pos=(1.05, 0.03, 0.98), aim=(0.52, 0.03, 0.85), w=1.20, h=0.45, intensity=900.0,
             temp=6000, camera_visible=False),
        dict(name="card_top", pos=(0.56, 0.03, 1.45), aim=(0.52, 0.03, 0.80), w=0.70, h=0.70, intensity=2500.0,
             temp=6000, camera_visible=False),
        dict(name="back", pos=(-0.30, 0.04, 1.55), aim=(0.52, 0.035, 0.90), w=0.50, h=0.50, intensity=90000.0,
             temp=6500, camera_visible=False),
        dict(name="back_l", pos=(-0.25, 0.45, 1.35), aim=(0.52, 0.04, 0.88), w=0.08, h=0.60, intensity=120000.0,
             temp=6000, camera_visible=False),
        dict(name="back_r", pos=(-0.25, -0.40, 1.35), aim=(0.52, 0.03, 0.90), w=0.08, h=0.60, intensity=120000.0,
             temp=6000, camera_visible=False),
    ],
    # wide/medium shots: key + fill on the arms from the front, backlights behind the bracket; nothing near the links
    "wide2": [
        dict(name="key", pos=(1.25, -0.85, 1.75), aim=(0.32, 0.0, 1.00), w=1.0, h=0.7, intensity=6000.0, temp=5200),
        dict(name="fill", pos=(1.35, 0.95, 1.10), aim=(0.30, 0.0, 0.95), w=1.4, h=1.0, intensity=1500.0, temp=5600),
        dict(name="back", pos=(-0.30, 0.04, 1.55), aim=(0.52, 0.035, 0.90), w=0.50, h=0.50, intensity=90000.0,
             temp=6500, camera_visible=False),
        dict(name="back_l", pos=(-0.25, 0.45, 1.35), aim=(0.52, 0.04, 0.88), w=0.08, h=0.60, intensity=120000.0,
             temp=6000, camera_visible=False),
        dict(name="back_r", pos=(-0.25, -0.40, 1.35), aim=(0.52, 0.03, 0.90), w=0.08, h=0.60, intensity=120000.0,
             temp=6000, camera_visible=False),
    ],
    # v2: no lights near the arm links (point-blank rims blew the black links out to white); backlights sit
    # behind and above the bracket, far enough that their falloff is even across the arms
    "pour2": [
        dict(name="key", pos=(1.00, -0.45, 1.20), aim=(0.52, 0.0, 0.92), w=0.30, h=0.30, intensity=1800.0, temp=5200),
        dict(name="fill", pos=(1.05, 0.50, 0.95), aim=(0.52, 0.04, 0.88), w=0.40, h=0.30, intensity=500.0, temp=5600),
        dict(name="rim", pos=(0.30, 0.04, 1.32), aim=(0.53, 0.03, 0.91), w=0.22, h=0.22, intensity=120000.0,
             temp=6500, camera_visible=False),
        dict(name="back", pos=(-0.30, 0.04, 1.55), aim=(0.52, 0.035, 0.90), w=0.50, h=0.50, intensity=90000.0,
             temp=6500, camera_visible=False),
        dict(name="back_l", pos=(-0.25, 0.45, 1.35), aim=(0.52, 0.04, 0.88), w=0.08, h=0.60, intensity=120000.0,
             temp=6000, camera_visible=False),
        dict(name="back_r", pos=(-0.25, -0.40, 1.35), aim=(0.52, 0.03, 0.90), w=0.08, h=0.60, intensity=120000.0,
             temp=6000, camera_visible=False),
        dict(name="bounce", pos=(0.95, 0.0, 0.78), aim=(0.52, 0.0, 0.95), w=0.5, h=0.25, intensity=800.0, temp=3200,
             camera_visible=False),
    ],
    # locked close-up of the pour: small near key on the glass + arms, strong cool rims behind the stream,
    # nothing on the back wall (stage lights dimmed by the caller) so the water reads against a dark ground
    "pour": [
        dict(name="key", pos=(1.00, -0.45, 1.20), aim=(0.52, 0.0, 0.92), w=0.30, h=0.30, intensity=1800.0, temp=5200),
        dict(name="fill", pos=(1.05, 0.50, 0.95), aim=(0.52, 0.04, 0.88), w=0.40, h=0.30, intensity=500.0, temp=5600),
        dict(name="rim", pos=(0.30, 0.04, 1.32), aim=(0.53, 0.03, 0.91), w=0.22, h=0.22, intensity=120000.0,
             temp=6500, camera_visible=False),
        dict(name="rim_low", pos=(0.22, 0.30, 0.98), aim=(0.53, 0.03, 0.90), w=0.25, h=0.15, intensity=50000.0,
             temp=6500, camera_visible=False),
        dict(name="rim_high", pos=(0.28, -0.25, 1.15), aim=(0.53, 0.02, 0.93), w=0.20, h=0.20, intensity=50000.0,
             temp=6500, camera_visible=False),
        dict(name="bounce", pos=(0.95, 0.0, 0.78), aim=(0.52, 0.0, 0.95), w=0.5, h=0.25, intensity=800.0, temp=3200,
             camera_visible=False),
        # dark-field glass lighting: two tall strips behind the glassware, either side, draw the glass edges
        dict(name="strip_l", pos=(0.30, 0.30, 0.95), aim=(0.52, 0.04, 0.90), w=0.04, h=0.45, intensity=60000.0,
             temp=6000, camera_visible=False),
        dict(name="strip_r", pos=(0.30, -0.22, 0.95), aim=(0.52, 0.03, 0.90), w=0.04, h=0.45, intensity=60000.0,
             temp=6000, camera_visible=False),
    ],
    "hero": [
        dict(name="key", pos=(1.25, -0.85, 1.75), aim=(0.32, 0.0, 1.00), w=1.0, h=0.7, intensity=9000.0, temp=5200),
        dict(name="fill", pos=(1.35, 0.95, 1.10), aim=(0.30, 0.0, 0.95), w=1.4, h=1.0, intensity=2200.0, temp=5600),
        dict(name="rim", pos=(0.30, 0.04, 1.32), aim=(0.53, 0.03, 0.91), w=0.22, h=0.22, intensity=60000.0,
             temp=6500, camera_visible=False),
        dict(name="rim_low", pos=(0.22, 0.30, 0.98), aim=(0.53, 0.03, 0.90), w=0.25, h=0.15, intensity=25000.0,
             temp=6500, camera_visible=False),
        dict(name="bounce", pos=(0.95, 0.0, 0.78), aim=(0.40, 0.0, 1.05), w=0.8, h=0.4, intensity=1200.0, temp=3200,
             camera_visible=False),
    ],
}


def add_rig(stage, name="hero", overrides=None, root="/World/RenderRig"):
    overrides = overrides or {}
    UsdGeom.Xform.Define(stage, root)
    out = []
    for spec in RIGS[name]:
        spec = dict(spec, **overrides.get(spec["name"], {}))
        if spec.get("intensity", 1.0) <= 0:
            continue
        lt = UsdLux.RectLight.Define(stage, f"{root}/{spec['name']}")
        lt.CreateWidthAttr(float(spec["w"]))
        lt.CreateHeightAttr(float(spec["h"]))
        lt.CreateIntensityAttr(float(spec["intensity"]))
        lt.CreateEnableColorTemperatureAttr(True)
        lt.CreateColorTemperatureAttr(float(spec["temp"]))
        if spec.get("cone"):
            sh = UsdLux.ShapingAPI.Apply(lt.GetPrim())
            sh.CreateShapingConeAngleAttr(float(spec["cone"]))
            sh.CreateShapingConeSoftnessAttr(0.4)
        if not spec.get("camera_visible", True):
            lt.GetPrim().CreateAttribute("visibleInPrimaryRay", Sdf.ValueTypeNames.Bool).Set(False)
        xf = UsdGeom.Xformable(lt.GetPrim())
        ub.set_pose(xf, spec["pos"], ub.look_at_quat(spec["pos"], spec["aim"]))
        out.append(spec["name"])
    return out
