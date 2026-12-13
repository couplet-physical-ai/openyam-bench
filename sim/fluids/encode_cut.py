"""Assemble a cut from rendered shot folders and encode it (ffmpeg), with an on-screen caption.

python sim/fluids/encode_cut.py --frames ~/yam-pour/frames/final_liquid --cut cut.json --out liquid_4k.mp4 \
    --caption "line 1" --caption "line 2" [--font Inter-Regular.ttf] [--proxy liquid_1080p.mp4]

cut.json: [{"shot": "estab", "start": 210, "end": 420, "step": 2}, ...] in edit order; frames are
<frames>/<shot>/<NNNNN>.png from render_cache.py. 30 fps output = every 2nd frame of the 60 fps bake.
"""
import argparse
import json
import os
import subprocess
import tempfile

ap = argparse.ArgumentParser()
ap.add_argument("--frames", required=True)
ap.add_argument("--cut", required=True)
ap.add_argument("--out", required=True)
ap.add_argument("--fps", type=int, default=30)
ap.add_argument("--caption", action="append", default=[])
ap.add_argument("--font", default=os.path.expanduser("~/yam-pour/fonts/Inter-Medium.ttf"))
ap.add_argument("--crf", type=int, default=16)
ap.add_argument("--proxy", default="", help="also write a 1080p proxy here")
args = ap.parse_args()

cut = json.load(open(args.cut)) if os.path.exists(args.cut) else json.loads(args.cut)
seq = tempfile.mkdtemp(prefix="cut_")
k = 0
missing = []
for sh in cut:
    for fi in range(int(sh["start"]), int(sh["end"]), int(sh.get("step", 2))):
        src = os.path.abspath(os.path.join(os.path.expanduser(args.frames), sh["shot"], f"{fi:05d}.png"))
        if not os.path.exists(src):
            missing.append(src)
            continue
        os.symlink(src, os.path.join(seq, f"{k:05d}.png"))
        k += 1
print("frames", k, "missing", len(missing), missing[:3], flush=True)
if missing:
    raise SystemExit("missing frames")


def vf(h):
    """Captions bottom-left, white Inter with a soft shadow over a neutral black falloff at the frame bottom
    (no box), fading in over 0.6 s. Text goes through textfile= so no filtergraph escaping is needed."""
    fs = max(14, int(round(h * 0.020)))
    pad = int(round(h * 0.045))
    parts = []
    n = len(args.caption)
    for i, line in enumerate(args.caption):
        tf = os.path.join(seq, f"cap{i}.txt")
        with open(tf, "w", encoding="utf-8") as fh:
            # ffmpeg 6.1 drawtext (harfbuzz) drops one trailing glyph per extra UTF-8 byte; pad with spaces
            fh.write(line + " " * (len(line.encode("utf-8")) - len(line)))
        y = f"h-{pad}-{(n - i) * int(fs * 1.55)}"
        parts.append(f"drawtext=fontfile={args.font}:textfile={tf}:fontsize={fs}:fontcolor=white"
                     f":alpha='if(lt(t,0.6),t/0.6,1)':x={pad}:y={y}"
                     f":shadowcolor=black@0.55:shadowx=0:shadowy={max(1, fs // 14)}")
    if not parts:
        return "null"
    w = h * 16 // 9
    shade = (f"[sh]format=rgba,geq=r=0:g=0:b=0:a='if(gt(Y,{h}*0.68),165*pow((Y-{h}*0.68)/({h}*0.32),1.3),0)'[shd];"
             f"[v][shd]overlay=0:0:format=auto:eof_action=repeat")
    return shade, ",".join(parts), w


def run(cmd):
    print(" ".join(cmd[:6]), "...", flush=True)
    subprocess.run(cmd, check=True)


def graph(h, scale=""):
    r = vf(h)
    if r == "null":
        return ["-vf", (scale or "null")]
    shade, text, w = r
    return ["-f", "lavfi", "-i", f"color=black:s={w}x{h}:r={args.fps}:d={1.0 / args.fps:.4f}",   # one frame, held
            "-filter_complex", f"[0:v]{scale or 'null'}[v];[1:v]null[sh];{shade},{text}[out]", "-map", "[out]"]


base = ["ffmpeg", "-hide_banner", "-loglevel", "error", "-y", "-framerate", str(args.fps), "-i", os.path.join(seq, "%05d.png")]
run(base + graph(2160) + ["-c:v", "libx264", "-preset", "slow", "-crf", str(args.crf), "-pix_fmt", "yuv420p",
                          "-profile:v", "high", "-level", "5.1", "-movflags", "+faststart", args.out])
if args.proxy:
    run(base + graph(1080, "scale=1920:1080:flags=lanczos") + ["-c:v", "libx264", "-preset", "slow", "-crf", "20",
                                                                "-pix_fmt", "yuv420p", "-movflags", "+faststart", args.proxy])
print("DONE", args.out, os.path.getsize(args.out) // (1 << 20), "MB", flush=True)
