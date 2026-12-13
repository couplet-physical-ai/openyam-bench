"""Faithful convex cooking helpers for the OpenYAM USD build (L12 world change; pure numpy / scipy, no Kit).

Why. Isaac's convex cooking (omni.physx 110.4 / PhysX quickhull, GPU-compatible hulls) loses shape in two ways, both
INSIDE the authored hull (cooked vertices are always a subset of the authored points):
  1. an absolute plane tolerance of ~0.7 mm: points that close to the hull are dropped, so small / thin pieces shrink
     (finger pad faces sat 0.23-0.37 mm behind the authored surface). Fix: author the piece COOK_SCALE x larger about
     its centroid with a 1 / COOK_SCALE scale op (the tolerance becomes ~7 um at real size).
  2. at most 64 polygons per cooked hull: a dense (CoACD, curved) hull with hundreds of faces cooks to 60-64 polygons
     with 34-46 vertices and still loses 1-5 % even at x100. hullVertexLimit (64 by default, up to 255) changes
     nothing: the vertex limit is never reached. Fix: split the authored hull by planes into convex pieces that tile it
     exactly (split_depth), each piece cooked x100.
The split depth per hull comes from build/cook_split.json, written by tools/cook_split_probe.py from PhysX read-backs.
Geometry only: no limit, clamp or tuning of any physical quantity.
"""
from __future__ import annotations

import numpy as np

COOK_SCALE = 100.0


def split_depth(P, depth: int) -> list:
    """Cut the convex hull of P recursively `depth` times: each cut is the plane through the piece's hull-vertex
    centroid normal to its longest principal axis. A piece's points = the hull vertices on its side + the crossings of
    the hull's edges with the plane, so each piece IS hull(P) intersected with a half-space and the 2**depth pieces tile
    hull(P) exactly (no point moves, none is added off the authored surface). Deterministic."""
    from scipy.spatial import ConvexHull

    out, todo = [], [(np.asarray(P, dtype=np.float64), 0)]
    while todo:
        Q, d = todo.pop()
        h = ConvexHull(Q)
        if d >= depth:
            out.append(Q[h.vertices])
            continue
        V = Q[h.vertices]
        c = V.mean(axis=0)
        w, U = np.linalg.eigh(np.cov((V - c).T))
        n = U[:, int(np.argmax(w))]
        s = (Q - c) @ n
        X = []
        for tri in h.simplices:
            for i, k in ((tri[0], tri[1]), (tri[1], tri[2]), (tri[2], tri[0])):
                if s[i] * s[k] < 0:
                    t = s[i] / (s[i] - s[k])
                    X.append(Q[i] + t * (Q[k] - Q[i]))
        X = np.unique(np.round(np.array(X), 12), axis=0)
        hv = h.vertices
        todo += [(np.vstack([Q[hv][s[hv] > 0], X]), d + 1), (np.vstack([Q[hv][s[hv] < 0], X]), d + 1)]
    vol = ConvexHull(P).volume
    got = sum(ConvexHull(q).volume for q in out)
    assert abs(got - vol) <= 1e-9 * vol, (got, vol)
    return out


def hull_triangles(Q):
    """(vertices, triangle indices with outward right-handed winding) of the convex hull of Q."""
    from scipy.spatial import ConvexHull

    h = ConvexHull(Q)
    V = Q[h.vertices]
    idx = {int(v): i for i, v in enumerate(h.vertices)}
    tris = []
    for tri, e in zip(h.simplices, h.equations):
        a, b, c = (int(x) for x in tri)
        if np.dot(np.cross(Q[b] - Q[a], Q[c] - Q[a]), e[:3]) < 0:
            b, c = c, b
        tris += [idx[a], idx[b], idx[c]]
    return V, tris


def x100(P):
    """(centroid c, points (P - c) * COOK_SCALE as float32)."""
    P = np.asarray(P, dtype=np.float64)
    c = P.mean(axis=0)
    return c, ((P - c) * COOK_SCALE).astype(np.float32)
