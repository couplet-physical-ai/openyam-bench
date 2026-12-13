#!/usr/bin/env python3
"""Minimal URDF FK + CPU preview renderer (no GPU, no ROS). QA for the generated OpenYAM URDFs.

  python urdf_preview.py ../urdf/openyam.urdf out.png --q joint1=0 joint2=0.437 ... [--fk]
"""
from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

import numpy as np
import trimesh
from lxml import etree
from PIL import Image, ImageDraw
from trimesh.transformations import euler_matrix, rotation_matrix


def T(xyz, rpy):
    M = euler_matrix(*rpy, "sxyz")
    M[:3, 3] = xyz
    return M


def parse(urdf: Path):
    root = etree.parse(str(urdf)).getroot()
    mats = {m.get("name"): [float(x) for x in m.find("color").get("rgba").split()] for m in root.findall("material") if m.find("color") is not None}
    links = {}
    for L in root.findall("link"):
        vis = []
        for v in L.findall("visual"):
            o = v.find("origin")
            xyz = [float(x) for x in o.get("xyz", "0 0 0").split()] if o is not None else [0, 0, 0]
            rpy = [float(x) for x in o.get("rpy", "0 0 0").split()] if o is not None else [0, 0, 0]
            mesh = v.find("geometry/mesh")
            mat = v.find("material")
            if mesh is not None:
                vis.append((str((urdf.parent / mesh.get("filename")).resolve()), T(xyz, rpy), mats.get(mat.get("name") if mat is not None else "", [0.5, 0.5, 0.5, 1])))
        links[L.get("name")] = vis
    joints = []
    for J in root.findall("joint"):
        o = J.find("origin")
        ax = J.find("axis")
        mim = J.find("mimic")
        joints.append(dict(name=J.get("name"), type=J.get("type"), parent=J.find("parent").get("link"), child=J.find("child").get("link"),
                           M=T([float(x) for x in o.get("xyz").split()], [float(x) for x in o.get("rpy").split()]),
                           axis=np.array([float(x) for x in ax.get("xyz").split()]) if ax is not None else None,
                           mimic=mim.get("joint") if mim is not None else None))
    return links, joints


def fk(links, joints, q: dict):
    children = {j["child"] for j in joints}
    roots = [l for l in links if l not in children]
    X = {r: np.eye(4) for r in roots}
    pending = list(joints)
    while pending:
        rest = []
        for j in pending:
            if j["parent"] not in X:
                rest.append(j)
                continue
            val = q.get(j["mimic"] or j["name"], 0.0)
            if j["type"] in ("revolute", "continuous"):
                Mq = rotation_matrix(val, j["axis"])
            elif j["type"] == "prismatic":
                Mq = np.eye(4)
                Mq[:3, 3] = j["axis"] * val
            else:
                Mq = np.eye(4)
            X[j["child"]] = X[j["parent"]] @ j["M"] @ Mq
        if len(rest) == len(pending):
            break
        pending = rest
    return X


def render(items, out, views=((20, -60), (0, -90), (0, 0), (90, -90)), res=480, npts=500000, axes_len=0.0, frames=()):
    pts, nrm, col = [], [], []
    tot = sum(m.area for m, _ in items)
    for m, c in items:
        n = max(1500, int(npts * m.area / tot))
        p, fi = trimesh.sample.sample_surface(m, n)
        pts.append(p)
        nrm.append(m.face_normals[fi])
        col.append(np.tile(np.array(c[:3]), (len(p), 1)))
    P, N, C = np.vstack(pts), np.vstack(nrm), np.vstack(col)
    lo, hi = P.min(0), P.max(0)
    ctr = (lo + hi) / 2
    rad = np.linalg.norm(hi - lo) / 2 * 1.05
    tiles = []
    for el, az in views:
        e, a = math.radians(el), math.radians(az)
        Rz = np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])
        Rx = np.array([[1, 0, 0], [0, math.cos(e), -math.sin(e)], [0, math.sin(e), math.cos(e)]])
        R = Rx @ Rz
        Q = (P - ctr) @ R.T
        NN = N @ R.T
        u = ((Q[:, 0] / rad) * 0.5 + 0.5) * (res - 1)
        v = ((-Q[:, 2] / rad) * 0.5 + 0.5) * (res - 1)
        d = Q[:, 1]
        ui = np.clip(u.astype(int), 0, res - 1)
        vi = np.clip(v.astype(int), 0, res - 1)
        idx = vi * res + ui
        zb = np.full(res * res, np.inf)
        np.minimum.at(zb, idx, d)
        vis = d <= zb[idx] + rad * 0.004
        L = np.array([0.4, -0.8, 0.5])
        L /= np.linalg.norm(L)
        sh = 0.30 + 0.70 * np.abs(NN @ L)
        img = np.full((res * res, 3), 0.97)
        cc = np.clip(C * sh[:, None] + 0.04, 0, 1)
        img[idx[vis]] = cc[vis]
        im = Image.fromarray((img.reshape(res, res, 3) * 255).astype(np.uint8))
        dr = ImageDraw.Draw(im)
        for name, Mf in frames:
            o = (Mf[:3, 3] - ctr) @ R.T
            for k, colr in enumerate([(220, 40, 40), (40, 160, 40), (40, 80, 220)]):
                tip = (Mf[:3, 3] + Mf[:3, k] * 0.05 - ctr) @ R.T
                p0 = ((o[0] / rad) * 0.5 + 0.5) * (res - 1), ((-o[2] / rad) * 0.5 + 0.5) * (res - 1)
                p1 = ((tip[0] / rad) * 0.5 + 0.5) * (res - 1), ((-tip[2] / rad) * 0.5 + 0.5) * (res - 1)
                dr.line([p0, p1], fill=colr, width=2)
        dr.text((5, 5), f"el={el} az={az}", fill=(60, 60, 60))
        tiles.append(im)
    W = Image.new("RGB", (res * len(tiles), res), "white")
    for k, t in enumerate(tiles):
        W.paste(t, (k * res, 0))
    W.save(out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("urdf")
    ap.add_argument("out")
    ap.add_argument("--q", nargs="*", default=[])
    ap.add_argument("--frames", nargs="*", default=[])
    ap.add_argument("--views", default="20,-60;0,-90;0,0;90,-90")
    args = ap.parse_args()
    links, joints = parse(Path(args.urdf))
    q = {k: float(v) for k, v in (s.split("=") for s in args.q)}
    X = fk(links, joints, q)
    items = []
    for ln, vis in links.items():
        for fn, Mv, rgba in vis:
            m = trimesh.load(fn, force="mesh")
            m.apply_transform(X[ln] @ Mv)
            c = rgba[:3]
            if max(c) < 0.12:  # lift near-black so shading reads in the preview
                c = [x + 0.22 for x in c]
            items.append((m, c))
    frames = [(f, X[f]) for f in args.frames if f in X]
    for f, M in frames:
        print(f, np.round(M[:3, 3], 4).tolist())
    views = [tuple(float(x) for x in v.split(",")) for v in args.views.split(";")]
    render(items, args.out, views=views, frames=frames)


if __name__ == "__main__":
    sys.exit(main())
