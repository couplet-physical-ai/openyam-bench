#!/usr/bin/env python3
"""cook_check: fail when a robot collision hull can be cooked more than 1 % smaller than authored (L12 world change).

pxr + numpy / scipy only (no Isaac), seconds. Isaac's convex cooking only cooks INSIDE the authored hull (an absolute
~0.7 mm plane tolerance and at most 64 polygons per hull: tools/cook_split.py). The build fixes every hull
(usd_post.py: split_dense_hulls from build/cook_split.json, then faithful_cooking x100 on every collider, asserted to
be all of them); this is the guard that a rebuilt or edited USD did not lose that, and that a hull whose mesh is new or
changed since the probe (build/cook_split.json `points_sha256`, keyed by meshes/collision/<hull>.obj) is not trusted
blindly.

  python assets/openyam/tools/cook_check.py            # every usd/*.usd* (every bracket variant); exit 1 on a failure
  python assets/openyam/tools/cook_check.py --validate # the predictor against this repo's Isaac measurements

Rules, per hull (a hull = its prim + its <name>_sK split pieces):
  (a) every piece carries the x100 cook ops (translate:cookCentroid . scale:cookScale) and the hull has the 2**depth
      pieces build/cook_split.json asks for;
  (b) a hull the probe did not measure (not in build/cook_split.json, or its mesh's points sha256 changed) fails when
      the predictor says any piece may cook > 1 % short (predicted > 0.5 %); else it is reported;
  (c) the pieces tile the hull of meshes/collision/<hull>.obj (sum of the pieces = their union's hull = the mesh's
      hull, pieces pairwise separated).
The predictor is the lab's (physical-ai-lab tools/cookcheck.py, same code): quickhull with the plane tolerance
0.7 mm x max(1, extent m) + farthest-point insertion capped at 64 polygons, flag > 0.5 %. Validated on the robot's
measurements (`--validate`): 82 of 96 as-is hulls > 1 % short (157b74e build, PhysX read-back): 0 false negatives,
4 false positives; the 228 x100 / split-depth measurements of build/cook_split.json: 0 false negatives.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import re
import sys
from pathlib import Path

import numpy as np

ASSET = Path(__file__).resolve().parents[1]
OP_C, OP_S = "xformOp:translate:cookCentroid", "xformOp:scale:cookScale"
COOK_SCALE = 100.0
PLANE_TOL_M = 0.0007
POLY_LIMIT = 64
PRED_FLAG_PCT = 0.5
TILE_REL = 1e-4
PIECE = re.compile(r"^(.*)_s(\d+)$")


def points_sha256(points) -> str:
    return hashlib.sha256(np.ascontiguousarray(np.asarray(points, dtype="<f4").reshape(-1, 3)).tobytes()).hexdigest()


def obj_points(path: Path):
    """The vertices of an .obj exactly as tools/cook_split_probe.py reads them (float32)."""
    return np.array([[float(x) for x in ln.split()[1:4]] for ln in Path(path).read_text().splitlines()
                     if ln.startswith("v ")], dtype=np.float64).astype(np.float32).astype(np.float64)


# ------------------------------------------------------------------------------------------- predictor (= the lab's)
def _hull(P):
    from scipy.spatial import ConvexHull
    return ConvexHull(P)


def polycount(h, rel: float = 1e-9) -> int:
    eq = h.equations
    s = max(1e-30, float(np.abs(h.points).max()))
    key = np.round(np.hstack([eq[:, :3], eq[:, 3:] / s]) / rel).astype(np.int64)
    return len({tuple(k) for k in key})


def _start(V):
    idx = []
    for ax in range(3):
        for i in (int(np.argmin(V[:, ax])), int(np.argmax(V[:, ax]))):
            if i not in idx:
                idx.append(i)
    while True:
        try:
            return idx, _hull(V[idx])
        except Exception:   # noqa: BLE001
            if len(idx) >= len(V):
                raise
            c = V[idx].mean(axis=0)
            d = np.linalg.norm(V - c, axis=1)
            d[idx] = -1.0
            idx.append(int(np.argmax(d)))


def tol_hull(V, tol: float):
    idx, h = _start(V)
    while True:
        D = V @ h.equations[:, :3].T + h.equations[:, 3]
        f = np.argmax(D, axis=1)
        dm = D[np.arange(len(V)), f]
        out = np.nonzero(dm > tol)[0]
        if not len(out):
            return h
        best: dict = {}
        for i in out:
            k = int(f[i])
            if k not in best or dm[i] > dm[best[k]]:
                best[k] = int(i)
        idx = sorted(set(idx) | set(best.values()))
        h = _hull(V[idx])


def capped_hull(V, tol: float, cap: int = POLY_LIMIT):
    idx, h = _start(V)
    while True:
        D = (V @ h.equations[:, :3].T + h.equations[:, 3]).max(axis=1)
        D[idx] = -np.inf
        i = int(np.argmax(D))
        if D[i] <= tol:
            return h
        h2 = _hull(V[idx + [i]])
        if polycount(h2) > cap:
            return h
        idx.append(i)
        h = h2


def predict(points, meters_per_unit: float = 1.0) -> dict:
    P = np.asarray(points, dtype=np.float64).reshape(-1, 3)
    try:
        H = _hull(P)
    except Exception:   # noqa: BLE001
        return {"loss_pct": None, "flag": True, "polygons": None, "why": "degenerate: no faithful convex cook"}
    V = P[H.vertices]
    ext_m = float(np.ptp(V, axis=0).max()) * meters_per_unit
    tol = PLANE_TOL_M * max(1.0, ext_m) / meters_per_unit
    h = tol_hull(V, tol)
    loss = 100.0 * (H.volume - h.volume) / H.volume
    poly = polycount(h)
    why = f"plane tolerance: predicted {-loss:+.2f} %"
    if poly > POLY_LIMIT:
        lc = 100.0 * (H.volume - capped_hull(V, tol).volume) / H.volume
        if lc >= loss:
            loss, why = lc, f"{poly} polygons > {POLY_LIMIT}: predicted {-lc:+.2f} %"
    return {"loss_pct": round(loss, 4), "flag": loss > PRED_FLAG_PCT, "polygons": poly, "why": why}


# ------------------------------------------------------------------------------------------- the check
def table_status(key: str, table: dict, asset: Path = ASSET) -> str | None:
    """None when build/cook_split.json measured this hull's current mesh; else why not (usd_post.py logs it)."""
    if key not in (table.get("measured") or {}):
        return "not measured by tools/cook_split_probe.py"
    obj = Path(asset) / "meshes/collision" / f"{key}.obj"
    if table.get("points_sha256") and obj.exists() and table["points_sha256"].get(key) != points_sha256(obj_points(obj)):
        return "its mesh changed since the probe (points sha256)"
    return None


def _vol(P) -> float:
    return float(_hull(np.asarray(P, dtype=np.float64)).volume)


def _separated(Qs) -> bool:
    eps = 1e-6 * float(np.ptp(np.vstack(Qs), axis=0).max())
    hs = [_hull(Q) for Q in Qs]
    for i in range(len(Qs)):
        for j in range(i + 1, len(Qs)):
            D = Qs[j] @ hs[i].equations[:, :3].T + hs[i].equations[:, 3]
            if not bool((D.min(axis=0) >= -eps).any()):
                return False
    return True


def bracket_cols(asset: Path = ASSET) -> dict:
    """{bracket variant: [mesh stem of collision_0, collision_1, ...]} (build/manifest.json, as usd_post.py
    build_bimanual names them)."""
    f = Path(asset) / "build/manifest.json"
    if not f.exists():
        return {}
    man = json.loads(f.read_text()).get("bracket") or {}
    out = {"middle_bracket": man.get("collisions") or [], "frame_with_handles": (man.get("frame_with_handles") or {}).get("collisions") or []}
    return {k: [Path(fn).stem for fn in v] for k, v in out.items()}


def hull_key(name: str, sel: str | None = None, cols: dict | None = None) -> str:
    """The mesh key (meshes/collision/<key>.obj, build/cook_split.json) of a hull prim: follower_l_link3_c4 -> link3_c4;
    a bracket variant's collision_<k> -> its manifest mesh."""
    m = re.fullmatch(r"collision_(\d+)", name)
    if m and sel and cols and sel in cols and int(m.group(1)) < len(cols[sel]):
        return cols[sel][int(m.group(1))]
    for pre in ("follower_l_", "follower_r_"):
        if name.startswith(pre):
            return name[len(pre):]
    return name


def collect(asset: Path = ASSET) -> dict:
    """{(file, bracket variant, parent path, hull name): [(prim name, xformOpOrder, cook ops, points)]} of every convex
    collision hull in usd/*.usd* (every 'bracket' variant of the default prim)."""
    from pxr import Usd, UsdGeom, UsdPhysics

    groups: dict = {}
    for f in sorted((asset / "usd").glob("*.usd*")):
        st = Usd.Stage.Open(str(f))
        dp = st.GetDefaultPrim()
        sels = [None]
        if dp and dp.GetVariantSets().HasVariantSet("bracket"):
            sels = list(dp.GetVariantSets().GetVariantSet("bracket").GetVariantNames())
        for sel in sels:
            if sel is not None:
                dp.GetVariantSets().GetVariantSet("bracket").SetVariantSelection(sel)   # in memory, never saved
            for p in Usd.PrimRange(st.GetPseudoRoot(), Usd.TraverseInstanceProxies()):
                if not (p.IsA(UsdGeom.Mesh) and p.HasAPI(UsdPhysics.CollisionAPI)):
                    continue
                a = p.GetAttribute("physics:approximation")
                if not a or a.Get() != "convexHull":
                    groups.setdefault(("not convexHull", None, str(p.GetPath()), p.GetName()), [])
                    continue
                name = p.GetName()
                m = PIECE.match(name)
                order = [str(x) for x in (p.GetAttribute("xformOpOrder").Get() or [])]
                ops = {nm: tuple(float(v) for v in p.GetAttribute(nm).Get()) for nm in order if nm in (OP_C, OP_S)}
                groups.setdefault((f.name, sel, str(p.GetPath().GetParentPath()), m.group(1) if m else name), []).append(
                    (name, order, ops, np.array(p.GetAttribute("points").Get(), dtype=np.float64)))
    return groups


def check(asset: Path = ASSET) -> dict:
    asset = Path(asset)
    csf = asset / "build/cook_split.json"
    cs = json.loads(csf.read_text()) if csf.exists() else {}
    depth, measured, hashes = cs.get("depth", {}), cs.get("measured", {}), cs.get("points_sha256", {})
    findings, counts, seen = [], {}, set()
    cols = bracket_cols(asset)

    def add(rule, where, msg, fail):
        findings.append({"rule": rule, "where": where, "msg": msg, "fail": fail})

    for (fname, sel, parent, bname), items in sorted(collect(asset).items(), key=lambda kv: tuple(map(str, kv[0]))):
        where = f"usd/{fname}" + (f" (bracket={sel})" if sel else "") + f" {parent}/{bname}"
        if fname == "not convexHull":
            add("a", parent, "a collision mesh that is not a convexHull: faithful_cooking covers convex hulls only", True)
            continue
        key = hull_key(bname, sel, cols)
        counts["hull prims"] = counts.get("hull prims", 0) + len(items)
        lacking = [nm for nm, order, ops, _ in items if order[-2:] != [OP_C, OP_S] or
                   any(abs(v - 1.0 / COOK_SCALE) > 1e-12 for v in ops.get(OP_S, (1.0,)))]
        if lacking:
            add("a", where, f"no x{COOK_SCALE:g} cook ops on {lacking} (usd_post.py faithful_cooking)", True)
            continue
        items = sorted(items, key=lambda it: 0 if it[0] == bname else int(PIECE.match(it[0]).group(2)))
        d = int(depth.get(key, 0))
        if len(items) != 2 ** d:
            add("a", where, f"split depth {d} (build/cook_split.json) needs {2 ** d} pieces, found {len(items)}", True)
            continue
        sig = (key, tuple(points_sha256(X) for _, _, _, X in items))
        if sig in seen:
            continue
        seen.add(sig)
        Qs = [X * np.asarray(ops[OP_S]) + np.asarray(ops[OP_C]) for _, _, ops, X in items]
        obj = asset / "meshes/collision" / f"{key}.obj"
        P = obj_points(obj) if obj.exists() else None
        U, S = _vol(np.vstack(Qs)), sum(_vol(Q) for Q in Qs)
        A = _vol(P) if P is not None else None
        ok = abs(S - U) <= TILE_REL * U and (len(Qs) == 1 or _separated(Qs)) and (A is None or abs(U - A) <= TILE_REL * A)
        if not ok:
            add("c", where, f"the pieces do not tile meshes/collision/{key}.obj's hull (sum {S:.6g}, union {U:.6g}, mesh "
                f"{A if A is None else f'{A:.6g}'})", True)
            continue
        if key in measured and P is not None and hashes.get(key) == points_sha256(P):
            counts["hulls measured and fixed (unique geometry)"] = counts.get("hulls measured and fixed (unique geometry)", 0) + 1
            continue
        prs = [predict(X) for _, _, _, X in items]
        flag = any(pr["flag"] for pr in prs)
        worst = max(prs, key=lambda pr: -1 if pr["loss_pct"] is None else pr["loss_pct"])
        why = ("not measured by tools/cook_split_probe.py" if key not in measured else
               "its mesh changed since the probe (points sha256)" if P is not None else "no meshes/collision/<hull>.obj")
        counts["hulls unmeasured (unique geometry)"] = counts.get("hulls unmeasured (unique geometry)", 0) + 1
        add("b" if flag else "b-ok", where, f"{why}; predictor at the cook scale: {worst['why']}" +
            (": re-run tools/cook_split_probe.py (Isaac) and rebuild" if flag else ""), flag)
    fails = [f for f in findings if f["fail"]]
    return {"ok": not fails, "failures": len(fails), "counts": counts, "findings": findings}


def validate(asset: Path = ASSET) -> dict:
    """The predictor against this repo's measurements: as-is (x1) losses `asis_pct` (157b74e build, PhysX read-back)
    on the meshes, and the x100 / split-depth losses of `measured`. {as_is: {pos, fn, fp, neg}, x100: {...}}."""
    import importlib.util
    spec = importlib.util.spec_from_file_location("cook_split", Path(__file__).resolve().parent / "cook_split.py")
    CSP = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(CSP)
    cs = json.loads((asset / "build/cook_split.json").read_text())
    out = {}
    rows = []
    for key, pct in sorted((cs.get("asis_pct") or {}).items()):
        rows.append((key, pct, predict(obj_points(asset / "meshes/collision" / f"{key}.obj"))["flag"]))
    out["as_is"] = {"hulls": len(rows), "pos": sum(1 for _, p, _ in rows if p < -1), "fn": [k for k, p, f in rows if p < -1 and not f],
                    "fp": [k for k, p, f in rows if p >= -1 and f]}
    rows = []
    for key, by_d in sorted(cs.get("measured", {}).items()):
        P = obj_points(asset / "meshes/collision" / f"{key}.obj")
        for dk, v in sorted(by_d.items()):
            pieces = CSP.split_depth(P, int(dk[1:])) if int(dk[1:]) else [P]
            flag = any(predict((Q - Q.mean(axis=0)) * COOK_SCALE)["flag"] for Q in pieces)
            rows.append((f"{key} {dk}", v["loss_pct"], flag))
    out["x100"] = {"cases": len(rows), "pos": sum(1 for _, p, _ in rows if p < -1), "fn": [k for k, p, f in rows if p < -1 and not f],
                   "fp": len([k for k, p, f in rows if p >= -1 and f])}
    return out


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--asset", default=str(ASSET))
    ap.add_argument("--validate", action="store_true")
    a = ap.parse_args()
    if a.validate:
        v = validate(Path(a.asset))
        print(json.dumps(v, indent=1))
        return 0 if not v["as_is"]["fn"] and not v["x100"]["fn"] else 1
    rep = check(Path(a.asset))
    for k, v in sorted(rep["counts"].items()):
        print(f"[cook_check] {k}: {v}")
    for f in rep["findings"]:
        print(f"[cook_check] {'FAIL' if f['fail'] else 'reported'} ({f['rule']}) {f['where']}: {f['msg']}")
    print(f"[cook_check] {'OK' if rep['ok'] else 'FAILED'}: {rep['failures']} failing hull(s)")
    return 0 if rep["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
