"""Visual looks of the OpenYAM twin (UsdPreviewSurface inputs), shared by usd_post.py and strip_logo.py.

Arm + gripper body: Anvil's OpenYAM is black anodized aluminium, a satin finish. Near-black base, low metallic,
mid roughness, so under studio light it reads as black metal with soft highlights, not grey/chrome
(the first set, 0.022 / 0.35 / 0.42, rendered silver-grey under rim lights in the 4K pour; 0.008 / 0.10 / 0.40
was picked from a 4-way render test).
"""
LOOKS = {
    "arm_black": dict(diffuse=(0.008, 0.008, 0.0088), metallic=0.10, roughness=0.40),
    "gripper_body": dict(diffuse=(0.008, 0.008, 0.0088), metallic=0.10, roughness=0.40),
    "printed_black": dict(diffuse=(0.028, 0.028, 0.028), metallic=0.0, roughness=0.82),
    "aluminium_bead_blasted": dict(diffuse=(0.62, 0.63, 0.65), metallic=1.0, roughness=0.36),
    "camera_silver": dict(diffuse=(0.70, 0.71, 0.73), metallic=1.0, roughness=0.30),
    "lens_black": dict(diffuse=(0.005, 0.005, 0.006), metallic=0.0, roughness=0.08),
}
