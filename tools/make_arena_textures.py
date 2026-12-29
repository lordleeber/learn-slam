#!/usr/bin/env python3
"""make_arena_textures.py — the textures of the step-16 Gazebo world.

PX4's default world is a uniformly grey plane under a grey sky: no corner
for ORB-SLAM3 (or any feature front end) to track (step-16, seen in the
step-4 bags). sim/models/learn_slam_arena puts textured ground, walls and
boxes around the step-4 square; this script draws their textures, so that
no binary image has to live in git (ROADMAP rule 9).

Each texture is grey shapes (rectangles, rotated quadrilaterals, discs) of
log-uniform size on a slowly varying background: corners at every scale
the camera sees from a few metres to tens of metres, and nothing periodic
(a repeated pattern would give ORB-SLAM3 false matches and false loops).
Every texture has its own seed: the ground and the four walls each have
one, the pillars and blocks share three (box_a..c, on every face of a box).

The output is deterministic: the same --seed-base gives byte-identical PNG
files (pure numpy random generator + PIL, no time, no platform RNG), and
textures.json lists each file's sha256.

Usage: make_arena_textures.py --out DIR [--size PX] [--seed-base N] [--check]
  --out      directory for <name>.png and textures.json (created)
  --size     side of the square ground texture in px (default 4096); walls
             and boxes are scaled from it
  --check    do not write: exit 0 if DIR already holds exactly what would be
             written, 1 otherwise (the run script uses this to skip work)
Exit: 0 written / up to date, 1 --check found a difference, 2 usage error.
"""
import argparse
import hashlib
import io
import json
import math
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

# name: (width factor, height factor of --size, shapes per megapixel, smallest
# and largest shape side as a fraction of the texture's shorter side)
TEXTURES = {
    "ground": (1.0, 1.0, 1400, 0.0015, 0.05),
    "wall_east": (1.0, 0.25, 1400, 0.006, 0.25),
    "wall_north": (1.0, 0.25, 1400, 0.006, 0.25),
    "wall_south": (1.0, 0.25, 1400, 0.006, 0.25),
    "wall_west": (1.0, 0.25, 1400, 0.006, 0.25),
    "box_a": (0.25, 0.25, 1400, 0.01, 0.3),
    "box_b": (0.25, 0.25, 1400, 0.01, 0.3),
    "box_c": (0.25, 0.25, 1400, 0.01, 0.3),
}


def draw(w, h, density, smin, smax, seed):
    rng = np.random.default_rng(seed)
    # background: bilinear upsampling of a coarse random grid, grey 90..170
    gx, gy = 9, max(3, int(9 * h / w))
    coarse = rng.uniform(90, 170, (gy, gx)).astype(np.float32)
    bg = Image.fromarray(coarse.astype(np.uint8), "L").resize((w, h), Image.BILINEAR)
    im = bg.copy()
    d = ImageDraw.Draw(im)
    short = min(w, h)
    n = int(density * w * h / 1e6)
    lo, hi = math.log(smin * short), math.log(smax * short)
    sizes = np.sort(np.exp(rng.uniform(lo, hi, n)))[::-1]  # large first
    for s in sizes:
        cx, cy = rng.uniform(0, w), rng.uniform(0, h)
        g = int(rng.integers(0, 256))
        kind = rng.integers(0, 3)
        a = s * rng.uniform(0.4, 1.0)
        b = s * rng.uniform(0.4, 1.0)
        if kind == 0:  # axis-aligned rectangle
            d.rectangle([cx - a / 2, cy - b / 2, cx + a / 2, cy + b / 2], fill=g)
        elif kind == 1:  # rotated quadrilateral (corners at odd angles)
            t = rng.uniform(0, math.pi)
            pts = []
            for k in range(4):
                ang = t + k * math.pi / 2 + rng.uniform(-0.35, 0.35)
                r = (a if k % 2 == 0 else b) / 2 * rng.uniform(0.7, 1.3)
                pts.append((cx + r * math.cos(ang), cy + r * math.sin(ang)))
            d.polygon(pts, fill=g)
        else:  # disc
            d.ellipse([cx - a / 2, cy - a / 2, cx + a / 2, cy + a / 2], fill=g)
    return im


def png_bytes(im):
    buf = io.BytesIO()
    im.save(buf, format="PNG", optimize=False, compress_level=6)
    return buf.getvalue()


def build(size, seed_base):
    out = {}
    for k, (name, (fw, fh, dens, smin, smax)) in enumerate(TEXTURES.items()):
        w, h = max(16, int(size * fw)), max(16, int(size * fh))
        out[name] = png_bytes(draw(w, h, dens, smin, smax, seed_base + k))
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--out", required=True)
    ap.add_argument("--size", type=int, default=4096)
    ap.add_argument("--seed-base", type=int, default=16)
    ap.add_argument("--check", action="store_true")
    try:
        a = ap.parse_args(argv)
    except SystemExit as e:
        return 2 if e.code else 0
    if not 64 <= a.size <= 8192:
        print("error: --size must be 64..8192", file=sys.stderr)
        return 2
    files = build(a.size, a.seed_base)
    meta = {"size": a.size, "seed_base": a.seed_base,
            "files": {f"{n}.png": hashlib.sha256(b).hexdigest() for n, b in files.items()}}
    out = Path(a.out)
    if a.check:
        try:
            old = json.loads((out / "textures.json").read_text())
            same = old == meta and all(
                hashlib.sha256((out / f).read_bytes()).hexdigest() == h for f, h in meta["files"].items())
        except (OSError, ValueError):
            same = False
        return 0 if same else 1
    out.mkdir(parents=True, exist_ok=True)
    for n, b in files.items():
        (out / f"{n}.png").write_bytes(b)
    (out / "textures.json").write_text(json.dumps(meta, indent=2) + "\n")
    print(json.dumps(meta))
    return 0


if __name__ == "__main__":
    sys.exit(main())
