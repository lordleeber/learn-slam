#!/usr/bin/env python3
"""Relative motion between chosen frame pairs: an estimate against the truth.

For step-11: step-9's two-view geometry found the translation DIRECTION of
two MH_01 frame pairs (1000 -> 1010 and 1800 -> 1810, cam0 frame numbers)
off by 9.9 and 6.4 degrees, from fast rotation over a far scene. This tool
asks the same of a VO trajectory: for each pair (i, j) of frame numbers in
cam0/data.csv, the motion of frame j seen from frame i,
    T_ij = T_w_i^-1 T_w_j,
in the estimate and in the reference, compared directly (a relative
motion needs no alignment: both are expressed in camera i):
  - translation direction error [deg] (the angle between the two t_ij;
    NaN when either has length 0),
  - rotation error [deg] (the angle of R_ij_est^T R_ij_ref),
  - |t_ij| of both [m].
Stamps are matched exactly (nanoseconds) in the estimate; the reference is
interpolated (position linear, rotation slerp) at the frame's stamp.

Usage: relative_motion.py --est TRAJ.tum --ref GT.tum --frames CAM0_DATA_CSV
           --pairs 1000:1010,1800:1810
Both trajectories in TUM; JSON on stdout. Exit 0 ok, 2 usage, 3 bad input.
"""
import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np


class InputError(Exception):
    pass


def stamp_ns(s):
    sec, _, frac = s.partition(".")
    if not sec.isdigit() or (frac and not frac.isdigit()) or len(frac) > 9:
        raise InputError(f"not a stamp in seconds: {s!r}")
    return int(sec) * 1_000_000_000 + int(frac.ljust(9, "0") or 0)


def read_tum(path):
    t, rows = [], []
    for n, line in enumerate(Path(path).read_text().splitlines(), 1):
        if not line.strip() or line.startswith("#"):
            continue
        f = line.split()
        if len(f) != 8:
            raise InputError(f"{path}:{n}: want 8 fields, got {len(f)}")
        t.append(stamp_ns(f[0]))
        rows.append([float(v) for v in f[1:]])
    if not t:
        raise InputError(f"{path}: no poses")
    p = np.array(rows)
    q = p[:, [6, 3, 4, 5]]  # w, x, y, z
    return np.array(t, dtype=np.int64), p[:, :3], q / np.linalg.norm(q, axis=1, keepdims=True)


def rot(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def slerp(a, b, u):
    d = float(np.dot(a, b))
    if d < 0:
        b, d = -b, -d
    if d > 0.9995:
        q = a + u * (b - a)
        return q / np.linalg.norm(q)
    th = math.acos(d)
    return (math.sin((1 - u) * th) * a + math.sin(u * th) * b) / math.sin(th)


def pose_at(traj, t, exact):
    ts, p, q = traj
    if exact:
        k = np.searchsorted(ts, t)
        if k >= len(ts) or ts[k] != t:
            raise InputError(f"no estimate pose at t = {t} ns")
        return rot(q[k]), p[k]
    k = np.searchsorted(ts, t)
    if k == 0 or k >= len(ts):
        if k < len(ts) and ts[k] == t:
            return rot(q[k]), p[k]
        raise InputError(f"t = {t} ns is outside the reference")
    u = (t - ts[k - 1]) / (ts[k] - ts[k - 1])
    return rot(slerp(q[k - 1], q[k], u)), p[k - 1] + u * (p[k] - p[k - 1])


def angle_deg(a, b):
    na, nb = np.linalg.norm(a), np.linalg.norm(b)
    if na == 0 or nb == 0:
        return float("nan")  # no direction to compare: never a perfect 0
    c = np.dot(a, b) / (na * nb)
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


def rot_angle_deg(R):
    return math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(R) - 1) / 2))))


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--est", required=True)
    ap.add_argument("--ref", required=True)
    ap.add_argument("--frames", required=True, help="cam0/data.csv: frame number -> stamp")
    ap.add_argument("--pairs", required=True, help="i:j[,i:j...] frame numbers, 0-based")
    a = ap.parse_args(argv)
    try:
        pairs = [tuple(int(v) for v in s.split(":")) for s in a.pairs.split(",")]
        if any(len(p) != 2 or p[0] < 0 or p[1] <= p[0] for p in pairs):
            raise ValueError
    except ValueError:
        ap.error(f"--pairs wants i:j with 0 <= i < j, got {a.pairs!r}")
    try:
        frames = [int(l.split(",")[0]) for l in Path(a.frames).read_text().splitlines()
                  if l.strip() and not l.startswith("#")]
        est, ref = read_tum(a.est), read_tum(a.ref)
        out = []
        for i, j in pairs:
            if j >= len(frames):
                raise InputError(f"frame {j} past the end ({len(frames)} frames)")
            ti, tj = frames[i], frames[j]
            res = {"i": i, "j": j, "t_i_ns": ti, "t_j_ns": tj}
            for name, traj, exact in (("est", est, True), ("ref", ref, False)):
                Ri, pi = pose_at(traj, ti, exact)
                Rj, pj = pose_at(traj, tj, exact)
                res[name] = (Ri.T @ Rj, Ri.T @ (pj - pi))
            (Re, te), (Rr, tr) = res.pop("est"), res.pop("ref")
            res.update(t_direction_error_deg=angle_deg(te, tr), rotation_error_deg=rot_angle_deg(Re.T @ Rr),
                       t_norm_est_m=float(np.linalg.norm(te)), t_norm_ref_m=float(np.linalg.norm(tr)),
                       rotation_ref_deg=rot_angle_deg(Rr))
            out.append(res)
    except (OSError, InputError, ValueError) as e:
        print(f"relative_motion: {e}", file=sys.stderr)
        return 3
    print(json.dumps({"tool": "relative_motion", "est": a.est, "ref": a.ref, "pairs": out}, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
