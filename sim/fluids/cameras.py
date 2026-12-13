"""Camera programs: f(t_seconds, frame_index, n_frames) -> (eye, target, focal_mm, fstop, focus_m).

fstop 0 disables depth of field. Moves are slow and honest: dolly/orbit only, no cuts inside a program.
"""
import math

import numpy as np


def _ease(s):
    s = min(max(s, 0.0), 1.0)
    return s * s * (3 - 2 * s)


def proof(t, fi, n):
    """Fluid proof: slow 30-degree orbit around the tumbler from the front-left (progress = time over the
    823-frame kin2 bake, so a resumed render stays on the same path)."""
    s = _ease(t * 60.0 / 823.0)
    az = math.radians(-118 + 30 * s)
    r, h = 0.62, 0.30
    tgt = np.array([-0.045, 0.0, 0.115])
    eye = tgt + np.array([r * math.cos(az), r * math.sin(az), h - tgt[2]])
    return eye, tgt, 42.0, 0.0, float(np.linalg.norm(eye - tgt))


def proof_close(t, fi, n):
    """Close-up on the stream entering the tumbler."""
    s = _ease(fi / max(n - 1, 1))
    tgt = np.array([-0.012, 0.0, 0.118])
    az = math.radians(-100 + 14 * s)
    r = 0.36
    eye = tgt + np.array([r * math.cos(az), r * math.sin(az), 0.035])
    return eye, tgt, 85.0, 0.0, float(np.linalg.norm(eye - tgt))


PROGRAMS = dict(proof=proof, proof_close=proof_close)


def get(name):
    return PROGRAMS[name]


# ---------------------------------------------------------------- bench frame (world = bench, table top z 0.75)
CUP_HOLD = np.array([0.52, 0.05, 0.805])        # tumbler base while it fills (pour_bake, twin v2)


def _dolly(eye0, eye1, tgt0, tgt1, focal):
    def f(t, fi, n):
        s = _ease(fi / max(n - 1, 1))
        eye = np.asarray(eye0) + (np.asarray(eye1) - np.asarray(eye0)) * s
        tgt = np.asarray(tgt0) + (np.asarray(tgt1) - np.asarray(tgt0)) * s
        return eye, tgt, focal, 0.0, float(np.linalg.norm(eye - tgt))
    return f


# wide from the front-right: both arms, bracket, lift base, Devbox, the table
bench_wide = _dolly((1.78, -1.12, 1.42), (1.58, -0.94, 1.34), (0.30, 0.0, 0.86), (0.33, 0.0, 0.88), 26.0)
# wide from behind-right (over the robot's shoulder): lift base + Devbox in the foreground, pour on the table
rear_wide = _dolly((-1.30, -1.50, 1.78), (-1.12, -1.32, 1.70), (0.42, 0.02, 0.86), (0.45, 0.03, 0.88), 30.0)
# from the robot's left side
bench_side = _dolly((0.95, 1.20, 1.26), (0.82, 1.08, 1.22), (0.42, -0.02, 0.90), (0.45, -0.02, 0.90), 32.0)


def pour_close(t, fi, n):
    """Close-up on the stream entering the tumbler from the front-left, slow 12-degree orbit."""
    s = _ease(fi / max(n - 1, 1))
    tgt = CUP_HOLD + np.array([0.0, -0.01, 0.10])
    az = math.radians(42 - 12 * s)
    r = 0.44
    eye = tgt + np.array([r * math.cos(az), r * math.sin(az), 0.06])
    return eye, tgt, 70.0, 0.0, float(np.linalg.norm(eye - tgt))


PROGRAMS.update(bench_wide=bench_wide, rear_wide=rear_wide, pour_close=pour_close, bench_side=bench_side)

# debug / framing checks
top_debug = _dolly((0.75, 0.0, 2.3), (0.75, 0.0, 2.3), (0.40, 0.0, 0.75), (0.40, 0.0, 0.75), 18.0)
front_debug = _dolly((1.9, 0.0, 1.05), (1.9, 0.0, 1.05), (0.4, 0.0, 0.92), (0.4, 0.0, 0.92), 24.0)
PROGRAMS.update(top_debug=top_debug, front_debug=front_debug)

# real-arm pour: one continuous front three-quarter dolly (preview), and the 4K hero shots
front3q = _dolly((1.50, -0.80, 1.28), (1.28, -0.58, 1.20), (0.38, 0.0, 0.94), (0.42, 0.0, 0.92), 30.0)
PROGRAMS.update(front3q=front3q)
