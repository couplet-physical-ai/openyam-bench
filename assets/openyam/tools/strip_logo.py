"""Remove the engraved vendor logo from the arm link meshes.

The MuJoCo Menagerie i2rt_yam link meshes carry an engraved "i2RT" wordmark + logo on the -Y face of link2 and
link3 (0.5 mm deep). Exowatt's arms are Anvil OpenYAMs, so the twin shows a plain surface there (no logo at all).
The letters are the only vertices at the engraving depth inside the logo window; moving them back up to the face
plane fills the engraving (the letter walls collapse to zero-area faces, topology and vertex count unchanged).

    python assets/openyam/tools/strip_logo.py            # patch meshes/visual/*.obj + usd/*.usdc in place
                                                         # (also re-applies looks.LOOKS to the USD materials)
    build_openyam.py calls strip(vertices, link) before exporting the visual OBJs.
"""
import re
import sys
from pathlib import Path

import numpy as np

ASSET = Path(__file__).resolve().parents[1]

# link-frame windows: face normal, face plane offset (n . v), engraving depth, x range, |z| max
LOGOS = {
    "link2": dict(n=(0.0, -1.0, 0.0), face=0.0280, depth=0.0005, x=(0.088, 0.176), zmax=0.0080),
    "link3": dict(n=(0.0, -1.0, 0.0), face=0.0880, depth=0.0005, x=(-0.164, -0.077), zmax=0.0080),
}


def strip(V, link):
    """Return (vertices, n_moved). V: (N, 3) link-frame visual vertices."""
    spec = LOGOS.get(link)
    V = np.array(V, dtype=float, copy=True)
    if spec is None:
        return V, 0
    n = np.asarray(spec["n"], float)
    s = V @ n
    sel = ((V[:, 0] > spec["x"][0]) & (V[:, 0] < spec["x"][1]) & (np.abs(V[:, 2]) < spec["zmax"])
           & (s < spec["face"] - 0.5 * spec["depth"]) & (s > spec["face"] - 3.0 * spec["depth"]))
    V[sel] += np.outer(spec["face"] - s[sel], n)
    return V, int(sel.sum())


def patch_obj(path, link):
    lines = path.read_text().splitlines(keepends=True)
    vi = [i for i, ln in enumerate(lines) if ln.startswith("v ")]
    V = np.array([[float(x) for x in lines[i].split()[1:4]] for i in vi])
    V2, k = strip(V, link)
    for j, i in enumerate(vi):
        if not np.allclose(V[j], V2[j]):
            rest = lines[i].split()[4:]
            lines[i] = "v " + " ".join(f"{x:.8f}" for x in V2[j]) + ("" if not rest else " " + " ".join(rest)) + "\n"
    path.write_text("".join(lines))
    return k


def patch_usd(path):
    from pxr import Gf, Usd, UsdGeom, Vt  # noqa: F401
    st = Usd.Stage.Open(str(path))
    out = {}
    for p in st.Traverse():
        if not p.IsA(UsdGeom.Mesh) or UsdGeom.Imageable(p).ComputePurpose() != UsdGeom.Tokens.default_:
            continue
        m = re.search(r"(link2|link3)$", p.GetName())
        if not m:
            continue
        attr = UsdGeom.Mesh(p).GetPointsAttr()
        V = np.array(attr.Get(), dtype=float)
        V2, k = strip(V, m.group(1))
        if k:
            attr.Set(Vt.Vec3fArray.FromNumpy(V2.astype(np.float32)))
            out[str(p.GetPath())] = k
    st.GetRootLayer().Save()
    return out


def patch_looks(path):
    """Apply looks.LOOKS to the visual materials of a built arm USD (same rule as usd_post.py)."""
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from looks import LOOKS
    from pxr import Gf, Usd, UsdShade
    st = Usd.Stage.Open(str(path))
    n = 0
    for p in st.Traverse():
        if p.IsA(UsdShade.Material) and p.GetName() in LOOKS:
            L = LOOKS[p.GetName()]
            for nm, val in (("diffuseColor", Gf.Vec3f(*L["diffuse"])), ("metallic", L["metallic"]),
                            ("roughness", L["roughness"])):
                a = p.GetAttribute(f"inputs:{nm}")
                if a:
                    a.Set(val)
                    n += 1
    st.GetRootLayer().Save()
    return n


def main():
    for link in LOGOS:
        print("obj", link, patch_obj(ASSET / "meshes" / "visual" / f"{link}.obj", link), "vertices moved")
    for f in sorted((ASSET / "usd").glob("*.usdc")):
        print("usd", f.name, patch_usd(f), "looks inputs set", patch_looks(f))


if __name__ == "__main__":
    sys.exit(main())
