"""Procedural, watertight glassware meshes (numpy only, no USD dependency).

Everything is in metres, vessel-local frame: origin at the outer bottom centre, +Z up.
The pitcher's spout points to +X and its handle sits on -X.

A vessel wall is a 2-D (r, z) profile revolved about Z. The profile runs from the axis at the
outer bottom, up the outside, over a rounded lip and back down the inside to the axis at the
inner bottom, so the revolved surface is closed (watertight) and can be used directly as an
SDF collider and for mass properties.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np


# ----------------------------------------------------------------------------- profiles
def _arc(cx, cz, rad, a0, a1, n):
    a = np.linspace(a0, a1, n)
    return np.stack([cx + rad * np.cos(a), cz + rad * np.sin(a)], 1)


@dataclass
class VesselSpec:
    """Thick-walled vessel of revolution. All lengths in metres."""

    height: float            # outer height (rim top)
    r_bottom: float          # outer radius at z=0
    r_top: float             # outer radius at the rim
    wall: float              # wall thickness
    base: float              # base thickness (inner bottom height)
    fillet_out: float = 0.004
    fillet_in: float = 0.006
    # optional spout: radial pull of the rim towards +X
    spout_depth: float = 0.0      # m of outward pull at the lip
    spout_width: float = 0.35     # rad (gaussian sigma)
    spout_start: float = 0.05     # m below the rim where the pull starts
    spout_drop: float = 0.0       # m the lip is lowered at the spout tip
    n_seg: int = 160
    n_wall: int = 48

    def r_out(self, z):
        z = np.asarray(z, float)
        return self.r_bottom + (self.r_top - self.r_bottom) * np.clip(z / self.height, 0, 1)

    def r_in(self, z):
        return self.r_out(z) - self.wall

    def profile(self) -> np.ndarray:
        """(M,2) polyline (r,z) from outer bottom axis to inner bottom axis."""
        H, t, tb = self.height, self.wall, self.base
        fo, fi = self.fillet_out, self.fillet_in
        pts = [np.array([[0.0, 0.0]])]
        rb = float(self.r_out(0.0))
        pts.append(np.linspace([0.0, 0.0], [rb - fo, 0.0], 8)[1:])
        pts.append(_arc(rb - fo, fo, fo, -math.pi / 2, 0.0, 10)[1:])
        z_lip = H - t / 2
        zs = np.linspace(fo, z_lip, self.n_wall)[1:]
        pts.append(np.stack([self.r_out(zs), zs], 1))
        # rounded lip: half circle from outer to inner over the top
        ro, ri = float(self.r_out(z_lip)), float(self.r_out(z_lip)) - t
        pts.append(_arc((ro + ri) / 2, z_lip, t / 2, 0.0, math.pi, 14)[1:])
        zs = np.linspace(z_lip, tb + fi, self.n_wall)[1:]
        pts.append(np.stack([self.r_in(zs), zs], 1))
        rib = float(self.r_in(tb))
        pts.append(_arc(rib - fi, tb + fi, fi, 0.0, -math.pi / 2, 10)[1:])
        pts.append(np.linspace([rib - fi, tb], [0.0, tb], 8)[1:])
        return np.concatenate(pts, 0)

    def spout_offset(self, theta, z):
        """Outward radial pull (m) and lip drop for angle theta (0 = +X) at height z."""
        if self.spout_depth <= 0:
            return np.zeros_like(z), np.zeros_like(z)
        th = (theta + math.pi) % (2 * math.pi) - math.pi
        w = np.exp(-0.5 * (th / self.spout_width) ** 2)
        s = np.clip((z - (self.height - self.spout_start)) / self.spout_start, 0, 1)
        s = s * s * (3 - 2 * s)
        return self.spout_depth * w * s ** 1.5, self.spout_drop * w * s


def lathe(spec: VesselSpec):
    """Revolve the profile. Returns (V (N,3) float64, F (K,3) int32)."""
    prof = spec.profile()
    n = spec.n_seg
    th = np.linspace(0, 2 * math.pi, n, endpoint=False)
    verts, rings = [], []
    vid = 0
    for (r, z) in prof:
        if r < 1e-9:
            verts.append([[0.0, 0.0, z]])
            rings.append(np.array([vid]))
            vid += 1
            continue
        dr, dz = spec.spout_offset(th, np.full_like(th, z))
        rr = r + dr
        zz = z - dz
        ring = np.stack([rr * np.cos(th), rr * np.sin(th), zz], 1)
        verts.append(ring)
        rings.append(np.arange(vid, vid + n))
        vid += n
    V = np.concatenate(verts, 0)
    F = []
    for a, b in zip(rings[:-1], rings[1:]):
        if len(a) == 1 and len(b) == 1:
            continue
        if len(a) == 1:  # fan from pole a to ring b
            for i in range(n):
                F.append([a[0], b[i], b[(i + 1) % n]])
        elif len(b) == 1:
            for i in range(n):
                F.append([a[i], b[0], a[(i + 1) % n]])
        else:
            for i in range(n):
                j = (i + 1) % n
                F.append([a[i], b[i], b[j]])
                F.append([a[i], b[j], a[j]])
    F = np.asarray(F, np.int32)
    return V, _orient_outward(V, F)


def _orient_outward(V, F):
    vol = signed_volume(V, F)
    return F if vol > 0 else F[:, ::-1].copy()


# ----------------------------------------------------------------------------- handle
@dataclass
class HandleSpec:
    """D-shaped handle on the -X side of a vessel, swept rounded-rectangle tube."""

    z_top: float = 0.145
    z_bot: float = 0.045
    reach: float = 0.040       # centreline distance from the outer wall to the bar centreline
    thick: float = 0.012       # bar size along the vessel radius (X): the grasp squeezes this
    width: float = 0.020       # bar size along Y
    corner: float = 0.016      # path corner radius
    embed: float = 0.002       # how far the ends sink into the wall
    edge_round: float = 0.003  # cross-section corner radius
    n_path: int = 90
    n_sec: int = 28


def _rounded_rect(a, b, rc, n):
    """Closed rounded rectangle (half sizes a along u, b along v), counter-clockwise, n points."""
    rc = min(rc, a * 0.99, b * 0.99)
    per_corner = max(2, n // 4)
    pts = []
    for k, (cx, cy) in enumerate([(a - rc, b - rc), (-a + rc, b - rc), (-a + rc, -b + rc), (a - rc, -b + rc)]):
        a0 = k * math.pi / 2
        ang = np.linspace(a0, a0 + math.pi / 2, per_corner)
        pts.append(np.stack([cx + rc * np.cos(ang), cy + rc * np.sin(ang)], 1))
    return np.concatenate(pts, 0)


def handle_path(vessel: VesselSpec, h: HandleSpec) -> np.ndarray:
    """Centreline points (x, z) in the XZ plane, top attach -> bar -> bottom attach."""
    x_top = -(float(vessel.r_out(h.z_top)) - h.embed)
    x_bot = -(float(vessel.r_out(h.z_bot)) - h.embed)
    xb = -(float(vessel.r_out((h.z_top + h.z_bot) / 2)) + h.reach)
    c = h.corner
    seg = []
    seg.append(np.linspace([x_top, h.z_top], [xb + c, h.z_top], 12))
    seg.append(_arc(xb + c, h.z_top - c, c, math.pi / 2, math.pi, 14)[1:])
    seg.append(np.linspace([xb, h.z_top - c], [xb, h.z_bot + c], 24)[1:])
    seg.append(_arc(xb + c, h.z_bot + c, c, math.pi, 1.5 * math.pi, 14)[1:])
    seg.append(np.linspace([xb + c, h.z_bot], [x_bot, h.z_bot], 12)[1:])
    return np.concatenate(seg, 0)


def sweep_handle(vessel: VesselSpec, h: HandleSpec):
    path = handle_path(vessel, h)
    sec = _rounded_rect(h.thick / 2, h.width / 2, h.edge_round, h.n_sec)
    m = len(sec)
    verts = []
    for i, (x, z) in enumerate(path):
        p0 = path[max(i - 1, 0)]
        p1 = path[min(i + 1, len(path) - 1)]
        tng = np.array([p1[0] - p0[0], 0.0, p1[1] - p0[1]])
        tng /= np.linalg.norm(tng)
        ey = np.array([0.0, 1.0, 0.0])
        eu = np.cross(ey, tng)  # in-plane normal
        eu /= np.linalg.norm(eu)
        ring = np.array([x, 0.0, z])[None] + sec[:, :1] * eu[None] + sec[:, 1:2] * ey[None]
        verts.append(ring)
    V = np.concatenate(verts, 0)
    F = []
    for i in range(len(path) - 1):
        a, b = i * m, (i + 1) * m
        for k in range(m):
            k2 = (k + 1) % m
            F.append([a + k, b + k, b + k2])
            F.append([a + k, b + k2, a + k2])
    # end caps (fans around the centroid)
    for i in (0, len(path) - 1):
        cidx = len(V)
        V = np.vstack([V, V[i * m:(i + 1) * m].mean(0)])
        for k in range(m):
            k2 = (k + 1) % m
            if i == 0:
                F.append([cidx, i * m + k2, i * m + k])
            else:
                F.append([cidx, i * m + k, i * m + k2])
    F = np.asarray(F, np.int32)
    return V, _orient_outward(V, F)


def handle_boxes(vessel: VesselSpec, h: HandleSpec):
    """Box colliders (centre xyz, half-extents xyz) for the handle: bar + two arms."""
    path = handle_path(vessel, h)
    xb = path[:, 0].min()
    zt, zb = h.z_top, h.z_bot
    out = []
    # vertical bar (what the gripper pads squeeze along X)
    out.append(((xb, 0.0, (zt + zb) / 2), (h.thick / 2, h.width / 2, (zt - zb) / 2 + h.thick / 2)))
    for z in (zt, zb):
        x_wall = -float(vessel.r_out(z)) + h.embed
        cx = (x_wall + xb) / 2
        out.append(((cx, 0.0, z), (abs(x_wall - xb) / 2, h.width / 2, h.thick / 2)))
    return out


# ----------------------------------------------------------------------------- mesh utils
def signed_volume(V, F):
    a, b, c = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
    return float(np.einsum("ij,ij->i", a, np.cross(b, c)).sum() / 6.0)


def mass_properties(V, F, density):
    """Mass, centre of mass and inertia tensor (about COM) of a closed mesh (Mirtich/Eberly)."""
    a, b, c = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
    d = np.einsum("ij,ij->i", a, np.cross(b, c)) / 6.0  # signed tetra volumes
    vol = d.sum()
    com = ((a + b + c) / 4.0 * d[:, None]).sum(0) / vol
    # second moments via canonical tetrahedron formula
    def cov(x, y):
        return (x[:, 0] * y[:, 0] + x[:, 1] * y[:, 1] + x[:, 2] * y[:, 2])
    S = np.zeros((3, 3))
    for i in range(3):
        for j in range(3):
            ai, bi, ci = a[:, i], b[:, i], c[:, i]
            aj, bj, cj = a[:, j], b[:, j], c[:, j]
            s = (2 * (ai * aj + bi * bj + ci * cj)
                 + ai * bj + aj * bi + ai * cj + aj * ci + bi * cj + bj * ci) / 20.0
            S[i, j] = (s * d).sum()
    S = S - vol * np.outer(com, com)
    I = np.trace(S) * np.eye(3) - S
    m = density * vol
    return m, com, density * I, vol


def vertex_normals(V, F):
    n = np.zeros_like(V)
    fn = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]])
    for k in range(3):
        np.add.at(n, F[:, k], fn)
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    return n


# ----------------------------------------------------------------------------- presets
def pitcher_spec() -> tuple[VesselSpec, HandleSpec]:
    """~1.0 L glass jug: outer 96 mm dia (bottom) x 170 mm, 3 mm wall, spout on +X."""
    v = VesselSpec(height=0.170, r_bottom=0.048, r_top=0.046, wall=0.003, base=0.008,
                   spout_depth=0.017, spout_width=0.30, spout_start=0.055, spout_drop=0.004)
    h = HandleSpec(z_top=0.140, z_bot=0.045, reach=0.040, thick=0.012, width=0.020)
    return v, h


def cup_spec() -> VesselSpec:
    """~370 mL glass tumbler: outer 71->79 mm dia x 105 mm, 2.5 mm wall, 10 mm base."""
    return VesselSpec(height=0.105, r_bottom=0.0355, r_top=0.0395, wall=0.0025, base=0.010,
                      fillet_out=0.004, fillet_in=0.006)


def inner_volume(spec: VesselSpec, z_fill: float, n=400) -> float:
    """Liquid volume (m^3) from the inner bottom up to z_fill (ignores the bottom fillet)."""
    zs = np.linspace(spec.base, min(z_fill, spec.height), n)
    r = spec.r_in(zs)
    f = np.pi * r * r
    return float(((f[1:] + f[:-1]) * 0.5 * np.diff(zs)).sum())
