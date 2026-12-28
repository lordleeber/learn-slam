#!/usr/bin/env python3
"""Scale drift of a trajectory: estimated distance / true distance every 10 m.

ROADMAP step-12. The estimate is matched to the reference in time (as
tools/eval_traj.py does), aligned ONCE over the whole trajectory (sim3 for
a monocular estimate, whose scale is arbitrary; se3 for a metric one, so
its scale error shows too), then the true path is cut into consecutive
pieces of --segment-m metres of true path length. For each piece:
    ratio = estimated path length / true path length, over the same span,
both lengths summed over the matched poses taken every --step-s seconds
(0.5 s by default: summing every 5 ms pose would add the estimate's jitter
to its length; 0 = every pose). The last piece shorter than --segment-m is
left out (its length is reported as partial_m). A ratio of 1.0 everywhere
means no scale drift; with sim3 the global scale is taken out, so what is
left is how the scale CHANGES along the path.

Usage: scale_drift.py --est E --est-format F --ref R --ref-format F --align sim3|se3
           [--segment-m 10] [--step-s 0.5] [--t-max-diff 0.01]
JSON on stdout. Exit 0 ok, 2 usage, 3 bad input (unreadable, too few
matched poses, or a true path shorter than one piece).
"""
import argparse
import json
import statistics
import sys

import numpy as np
from evo.core import sync

import trajio

ALIGN = {"se3": False, "sim3": True}  # value = correct_scale


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--est", required=True)
    ap.add_argument("--est-format", required=True, choices=trajio.FORMATS)
    ap.add_argument("--ref", required=True)
    ap.add_argument("--ref-format", required=True, choices=trajio.FORMATS)
    ap.add_argument("--align", required=True, choices=sorted(ALIGN))
    ap.add_argument("--segment-m", type=float, default=10.0)
    ap.add_argument("--step-s", type=float, default=0.5)
    ap.add_argument("--t-max-diff", type=float, default=0.01)
    a = ap.parse_args(argv)
    if not a.segment_m > 0:
        ap.error("--segment-m must be > 0")
    if not a.step_s >= 0:
        ap.error("--step-s must be >= 0")
    try:
        est, _ = trajio.read(a.est, a.est_format)
        ref, _ = trajio.read(a.ref, a.ref_format)
    except trajio.TrajectoryInputError as e:
        print(f"scale_drift: {e}", file=sys.stderr)
        return 3
    try:
        ref_m, est_m = sync.associate_trajectories(ref, est, max_diff=a.t_max_diff)
    except sync.SyncException as e:
        print(f"scale_drift: no poses could be matched in time: {e}", file=sys.stderr)
        return 3
    if est_m.num_poses < 3:
        print(f"scale_drift: only {est_m.num_poses} poses matched; need >= 3", file=sys.stderr)
        return 3
    _, _, scale = est_m.align(ref_m, correct_scale=ALIGN[a.align])
    t = np.asarray(ref_m.timestamps)
    pr, pe = np.asarray(ref_m.positions_xyz), np.asarray(est_m.positions_xyz)
    # poses every step_s seconds (the first one, then the first at least step_s later, ...)
    keep = [0]
    for k in range(1, len(t)):
        if t[k] - t[keep[-1]] >= a.step_s:
            keep.append(k)
    keep = np.array(keep)
    dr = np.linalg.norm(np.diff(pr[keep], axis=0), axis=1)
    de = np.linalg.norm(np.diff(pe[keep], axis=0), axis=1)
    cum = np.concatenate([[0.0], np.cumsum(dr)])
    segments = []
    start = 0  # index into keep
    for k in range(1, len(keep)):
        if cum[k] - cum[start] >= a.segment_m:
            g, e = cum[k] - cum[start], float(de[start:k].sum())
            segments.append({"index": len(segments), "start_m": float(cum[start]), "gt_m": float(g),
                             "est_m": e, "ratio": e / g,
                             "t_start_s": float(t[keep[start]] - t[0]), "t_end_s": float(t[keep[k]] - t[0])})
            start = k
    if not segments:
        print(f"scale_drift: the true path ({cum[-1]:.2f} m) is shorter than one piece of {a.segment_m:g} m",
              file=sys.stderr)
        return 3
    ratios = [s["ratio"] for s in segments]
    out = {"tool": "scale_drift", "est": a.est, "ref": a.ref, "align": a.align, "align_scale": float(scale),
           "segment_m": a.segment_m, "step_s": a.step_s, "n_matched": int(est_m.num_poses),
           "path_m": float(cum[-1]), "partial_m": float(cum[-1] - cum[start]), "n_segments": len(segments),
           "ratio": {"median": statistics.median(ratios), "min": min(ratios), "max": max(ratios),
                     # null when the estimate did not move in the first piece
                     "last_over_first": ratios[-1] / ratios[0] if ratios[0] > 0 else None},
           "segments": segments}
    print(json.dumps(out, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
