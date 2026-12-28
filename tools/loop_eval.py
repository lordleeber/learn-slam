#!/usr/bin/env python3
"""Loop closures against the ground truth (ROADMAP step-14): precision and recall.

Inputs: loop_run's loops.csv (query and match keyframe times, the measured
pose of the query camera in the match camera), its keyframes (TUM, only the
times are used) and the ground truth of the same camera (TUM, e.g.
tools/euroc_cam_gt.py --rectify-with cam1). Times are matched to the
nearest ground-truth pose within --max-dt-s.

- a loop is correct when the measured relative pose agrees with the ground
  truth's: translation error < --max-trans-err m, and the rotation error,
  split in the ground truth's world frame (z vertical) into heading (about
  the vertical) and tilt, < --max-yaw-err and < --max-tilt-err deg. On the
  machine hall the ground truth's orientation is an estimate (the laser
  tracker measures position only): step-14 found its heading drifting by up
  to 4 deg over two minutes against both front ends' loops, while its tilt
  is held by gravity; hence the two limits;
- a query keyframe has an opportunity when a keyframe at least --min-gap-s
  older (the detector's own gap) is within --near-m of it with optical axes
  within --near-deg;
- a keyframe or loop with a time outside the ground truth (EuRoC's starts
  about a second after the first image) is left out and counted
  (keyframes_without_gt, unverifiable);
- precision = correct / checkable loops (null without any); recall = query
  keyframes with an opportunity and a correct loop / query keyframes with
  an opportunity.

Usage: loop_eval.py --loops loops.csv --keyframes keyframes.tum --gt gt.tum
                    --min-gap-s S --out eval.json [--max-trans-err M]
                    [--max-yaw-err DEG] [--max-tilt-err DEG] [--near-m M] [--near-deg DEG]
                    [--max-dt-s S]
Exit: 0 ok, 1 a bad row, 2 usage, 3 a missing file.
"""
import argparse
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np


def quat_to_R(x, y, z, w):
    n = math.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def T_of(p, q):
    T = np.eye(4)
    T[:3, :3] = quat_to_R(*q)
    T[:3, 3] = p
    return T


def rot_deg(R):
    # atan2 of sin and cos: acos alone loses digits near 0 (1e-6 deg from 12-digit quaternions)
    s = 0.5 * math.sqrt((R[2, 1] - R[1, 2]) ** 2 + (R[0, 2] - R[2, 0]) ** 2 + (R[1, 0] - R[0, 1]) ** 2)
    return math.degrees(math.atan2(s, (np.trace(R) - 1) / 2))


def read_tum(path):
    rows = [l.split() for l in Path(path).read_text().splitlines() if l.strip() and not l.startswith("#")]
    t = np.array([float(r[0]) for r in rows])
    T = [T_of([float(v) for v in r[1:4]], [float(v) for v in r[4:8]]) for r in rows]
    return t, T


class Fail(Exception):
    pass


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--loops", required=True)
    ap.add_argument("--keyframes", required=True)
    ap.add_argument("--gt", required=True)
    ap.add_argument("--min-gap-s", type=float, required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--max-trans-err", type=float, default=0.2)
    ap.add_argument("--max-yaw-err", type=float, default=5.0)
    ap.add_argument("--max-tilt-err", type=float, default=1.0)
    ap.add_argument("--near-m", type=float, default=1.0)
    ap.add_argument("--near-deg", type=float, default=30.0)
    ap.add_argument("--max-dt-s", type=float, default=0.01)
    a = ap.parse_args(argv)
    for f in (a.loops, a.keyframes, a.gt):
        if not Path(f).is_file():
            print(f"loop_eval: no such file: {f}", file=sys.stderr)
            return 3
    try:
        tg, Tg = read_tum(a.gt)

        def gt_at(t):  # None outside the ground truth
            i = int(np.argmin(np.abs(tg - t)))
            return Tg[i] if abs(tg[i] - t) <= a.max_dt_s else None

        tk, _ = read_tum(a.keyframes)
        Tk = [gt_at(t) for t in tk]
        opp = set()
        for i in range(len(tk)):
            if Tk[i] is None:
                continue
            for j in range(i):
                if Tk[j] is not None and tk[i] - tk[j] >= a.min_gap_s:
                    d = np.linalg.norm(Tk[i][:3, 3] - Tk[j][:3, 3])
                    ang = math.degrees(math.acos(max(-1.0, min(1.0, float(Tk[i][:3, 2] @ Tk[j][:3, 2])))))
                    if d < a.near_m and ang < a.near_deg:
                        opp.add(i)
                        break
        per = []
        recalled = set()
        with open(a.loops) as f:
            for row in csv.DictReader(f):
                try:
                    q_id, m_id, n_in = int(row["query"]), int(row["match"]), int(row["inliers"])
                    tq, tm = float(row["t_query"]), float(row["t_match"])
                    M = T_of([float(row[k]) for k in ("tx", "ty", "tz")], [float(row[k]) for k in ("qx", "qy", "qz", "qw")])
                except (KeyError, ValueError, TypeError) as e:
                    raise Fail(f"bad row in {a.loops}: {row} ({e})")
                gq, gm = gt_at(tq), gt_at(tm)
                if gq is None or gm is None:  # cannot be checked
                    per.append({"query": q_id, "match": m_id, "t_query": tq, "t_match": tm,
                                "inliers": n_in, "correct": None})
                    continue
                G = np.linalg.inv(gm) @ gq
                E = np.linalg.inv(G) @ M
                te, re = float(np.linalg.norm(E[:3, 3])), rot_deg(E[:3, :3])
                # the same error in the world frame: the orientation the loop gives the
                # query camera (GT of the match times the measured rotation) vs its GT
                D = (gm[:3, :3] @ M[:3, :3]) @ gq[:3, :3].T
                tilt = math.degrees(math.acos(max(-1.0, min(1.0, D[2, 2]))))
                yaw = abs(math.degrees(math.atan2(D[1, 0] - D[0, 1], D[0, 0] + D[1, 1])))
                ok = te < a.max_trans_err and yaw < a.max_yaw_err and tilt < a.max_tilt_err
                qi = int(np.argmin(np.abs(tk - tq)))
                if ok and abs(tk[qi] - tq) <= a.max_dt_s and qi in opp:
                    recalled.add(qi)
                per.append({"query": q_id, "match": m_id, "t_query": tq, "t_match": tm,
                            "inliers": n_in, "gt_distance_m": float(np.linalg.norm(G[:3, 3])),
                            "gt_angle_deg": rot_deg(G[:3, :3]), "trans_err_m": te, "rot_err_deg": re, "yaw_err_deg": yaw,
                            "tilt_err_deg": tilt, "correct": ok})
    except Fail as e:
        print(f"loop_eval: {e}", file=sys.stderr)
        return 1
    checkable = [p for p in per if p["correct"] is not None]
    n, c = len(checkable), sum(p["correct"] for p in checkable)
    out = {"tool": "loop_eval", "loops": len(per), "unverifiable": len(per) - n, "correct": c,
           "precision": (c / n if n else None), "keyframes": len(tk),
           "keyframes_without_gt": sum(T is None for T in Tk), "opportunities": len(opp), "recalled": len(recalled),
           "recall": (len(recalled) / len(opp) if opp else None),
           "thresholds": {"max_trans_err_m": a.max_trans_err, "max_yaw_err_deg": a.max_yaw_err,
                          "max_tilt_err_deg": a.max_tilt_err, "near_m": a.near_m,
                          "near_deg": a.near_deg, "min_gap_s": a.min_gap_s},
           "per_loop": per}
    Path(a.out).write_text(json.dumps(out, indent=2) + "\n")
    print(json.dumps({k: v for k, v in out.items() if k != "per_loop"}))
    return 0


if __name__ == "__main__":
    sys.exit(main())
