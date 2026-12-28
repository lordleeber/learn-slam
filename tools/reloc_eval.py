#!/usr/bin/env python3
"""Relocalised poses against the ground truth (ROADMAP step-14).

A map built from sequence A (loop_run) lives in A's VO world. A's estimated
trajectory and A's ground truth give the SE(3) from that world to the
ground truth's world (Umeyama without scale, on time-matched positions).
The poses that reloc_run found for sequence B (in the map's world) are
moved with it and compared with B's ground truth, which has to be in the
same frame as A's (EuRoC's machine hall sequences share the laser tracker's
frame). A relocalisation is good when its position error is below
--max-err-m. The rotation error is reported too; on the machine hall the
ground truth's orientation is an estimate (the tracker measures position
only), so the verdict uses the position.

Usage: reloc_eval.py --reloc reloc.tum --map-traj traj_a.tum --map-gt gt_a.tum
                     --gt gt_b.tum --out eval.json [--max-err-m M] [--seq-start-t T]
                     [--max-dt-s S]
--seq-start-t: B's first image time, for first_good_after_s (default: the
first time of B's ground truth).
Exit: 0 ok, 1 nothing to align the map with, 2 usage, 3 a missing file.
"""
import argparse
import json
import math
import statistics
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from loop_eval import read_tum, rot_deg  # noqa: E402


def stat(v):
    return None if not v else {"median": statistics.median(v), "min": min(v), "max": max(v), "n": len(v)}


def nearest(t_ref, t, max_dt):
    i = int(np.argmin(np.abs(t_ref - t)))
    return i if abs(t_ref[i] - t) <= max_dt else None


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    for k in ("--reloc", "--map-traj", "--map-gt", "--gt", "--out"):
        ap.add_argument(k, required=True)
    ap.add_argument("--max-err-m", type=float, default=0.3)
    ap.add_argument("--seq-start-t", type=float)
    ap.add_argument("--max-dt-s", type=float, default=0.01)
    a = ap.parse_args(argv)
    for f in (a.reloc, a.map_traj, a.map_gt, a.gt):
        if not Path(f).is_file():
            print(f"reloc_eval: no such file: {f}", file=sys.stderr)
            return 3
    te, Te = read_tum(a.map_traj)
    tg, Tg = read_tum(a.map_gt)
    P, Q = [], []
    for t, T in zip(te, Te):
        i = nearest(tg, t, a.max_dt_s)
        if i is not None:
            P.append(T[:3, 3]), Q.append(Tg[i][:3, 3])
    if len(P) < 3:
        print("reloc_eval: fewer than 3 time-matched poses to align the map with", file=sys.stderr)
        return 1
    P, Q = np.array(P), np.array(Q)
    mp, mq = P.mean(0), Q.mean(0)
    U, _, Vt = np.linalg.svd((Q - mq).T @ (P - mp))
    S = np.eye(3)
    S[2, 2] = np.sign(np.linalg.det(U @ Vt))
    R = U @ S @ Vt
    A = np.eye(4)
    A[:3, :3], A[:3, 3] = R, mq - R @ mp
    align_rmse = float(np.sqrt(np.mean(np.sum((P @ R.T + A[:3, 3] - Q) ** 2, axis=1))))
    tb, Tb = read_tum(a.gt)
    start = a.seq_start_t if a.seq_start_t is not None else float(tb[0])
    per = []
    if Path(a.reloc).stat().st_size:
        tr, Tr = read_tum(a.reloc)
        for t, T in zip(tr, Tr):
            i = nearest(tb, t, a.max_dt_s)
            if i is None:
                per.append({"t": float(t), "pos_err_m": None, "rot_err_deg": None, "good": None})
                continue
            M = A @ T
            e = float(np.linalg.norm(M[:3, 3] - Tb[i][:3, 3]))
            per.append({"t": float(t), "pos_err_m": e, "rot_err_deg": rot_deg(Tb[i][:3, :3].T @ M[:3, :3]),
                        "good": e < a.max_err_m})
    good = [p for p in per if p["good"]]
    out = {"tool": "reloc_eval", "relocalised": len(per), "without_gt": sum(p["good"] is None for p in per),
           "good": len(good), "max_err_m": a.max_err_m, "map_alignment_rmse_m": align_rmse,
           "first_good_t": good[0]["t"] if good else None,
           "first_good_after_s": (good[0]["t"] - start) if good else None,
           "pos_err_m": stat([p["pos_err_m"] for p in per if p["pos_err_m"] is not None]),
           "rot_err_deg": stat([p["rot_err_deg"] for p in per if p["rot_err_deg"] is not None]),
           "per_frame": per}
    Path(a.out).write_text(json.dumps(out, indent=2) + "\n")
    print(json.dumps({k: v for k, v in out.items() if k != "per_frame"}))
    return 0


if __name__ == "__main__":
    sys.exit(main())
