#!/usr/bin/env python3
"""Summarise the runs of scripts/run_vo_euroc.sh (step-11/12) into tables.

Reads every <out>/<seq>/<frontend>/run<i>/run.json and writes
  <out>/summary.json   {"combos": [...]} one entry per (seq, frontend)
  <out>/summary.md     the same as a Markdown table, for docs/baseline.md

Per (seq, frontend): number of runs, runs that lost tracking on some frame
(status "lost"), runs without an ATE (crash, timeout, no_trajectory,
eval_failed: "failed"), the count of every status, the lost frames summed
over all runs, and median / min / max over the runs that have an ATE (ok
and lost) of: ATE RMSE [m] (SE(3) alignment, one number per run, as the
ORB-SLAM3 baseline), the per-frame ATE median [m], RPE RMSE over 1 m [m],
keyframes, median and fewest PnP inliers in a frame, median ms per frame and wall time;
the alignment's scale, coverage (poses written / frames) and, for mono,
the number of segments (initialisations); and the scale drift
(tools/scale_drift.py: estimated / true distance every 10 m): the
smallest and largest ratio of any run and the median over the runs of
last piece / first piece. summary.md has a second table for the drift.
"Tracking never lost" for a combination means: no failed run and 0 lost
frames in every run.
Exit codes: 0 ok, 3 no run.json found.
"""
import argparse
import json
import statistics
import sys
from collections import Counter
from pathlib import Path

ORDER = ["orb", "klt", "mono"]
HAS_ATE = ("ok", "lost")


def stat(values):
    values = [v for v in values if v is not None]
    if not values:
        return None
    return {"median": statistics.median(values), "min": min(values), "max": max(values)}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--out-dir", required=True)
    a = ap.parse_args(argv)
    out = Path(a.out_dir)
    recs = [json.loads(p.read_text()) for p in sorted(out.glob("*/*/run*/run.json"))]
    if not recs:
        print(f"summarize_vo: no run.json under {out}", file=sys.stderr)
        return 3
    groups = {}
    for r in recs:
        groups.setdefault((r["seq"], r["frontend"]), []).append(r)
    combos = []
    for (seq, fe) in sorted(groups, key=lambda k: (k[0], ORDER.index(k[1]) if k[1] in ORDER else 99)):
        rs = sorted(groups[(seq, fe)], key=lambda r: r["run"])
        good = [r for r in rs if r["status"] in HAS_ATE]
        failed = len(rs) - len(good)
        lost_runs = sum(r["status"] == "lost" for r in rs)
        combos.append({
            "seq": seq, "frontend": fe, "reference": rs[0]["reference"], "align": rs[0]["align"],
            "align_scale": stat([r.get("align_scale") for r in good]),
            "coverage": stat([r.get("written_poses", r["frames"]) / r["frames"] for r in good if r.get("frames")]),
            "segments": stat([r.get("segments") for r in good]),
            "first_pose_frame": stat([r.get("first_pose_frame") for r in good]),
            "scale_ratio_min": min([r["scale_ratio_min"] for r in good if "scale_ratio_min" in r], default=None),
            "scale_ratio_max": max([r["scale_ratio_max"] for r in good if "scale_ratio_max" in r], default=None),
            "scale_last_over_first": stat([r.get("scale_last_over_first") for r in good]),
            "scale_ratios_all": [r.get("scale_ratios") for r in rs],
            "runs": len(rs), "failed": failed, "lost_runs": lost_runs,
            "lost_frames": sum(r.get("lost", 0) for r in good),
            "never_lost": failed == 0 and all(r.get("lost") == 0 for r in rs),
            "statuses": dict(Counter(r["status"] for r in rs)),
            "frames": stat([r.get("frames") for r in good]),
            "ate_rmse_m": stat([r.get("ate_rmse_m") for r in good]),
            "ate_rmse_m_all": [r.get("ate_rmse_m") for r in rs],
            "ate_median_m": stat([r.get("ate_median_m") for r in good]),
            "rpe_rmse_m": stat([r.get("rpe_rmse_m") for r in good]),
            "keyframes": stat([r.get("keyframes") for r in good]),
            "inliers_median": stat([r.get("inliers_median") for r in good]),
            "inliers_min": stat([r.get("inliers_min") for r in good]),
            "ms_per_frame_median": stat([r.get("ms_per_frame_median") for r in good]),
            "ms_per_frame_mean": stat([r.get("ms_per_frame_mean") for r in good]),
            "ba_window": rs[0].get("ba_window", 0),
            "ba_runs": stat([r.get("ba_runs") for r in good]),
            "ba_ms_mean": stat([r.get("ba_ms_mean") for r in good if r.get("ba_runs")]),
            "wall_s": stat([r["wall_s"] for r in rs]),
        })
    (out / "summary.json").write_text(json.dumps({"combos": combos}, indent=2) + "\n")

    def f(s, key, fmt):
        return "—" if s[key] is None else fmt.format(**s[key])

    lines = [
        "| sequence | front end | align | runs | failed | lost frames | ATE RMSE median [m] | ATE RMSE min–max [m] "
        "| per-frame ATE median [m] | RPE 1 m median [m] | keyframes median | inliers median | fewest inliers "
        "| ms/frame median "
        "| statuses |",
        "|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|",
    ]
    for c in combos:
        st = ", ".join(f"{k} {v}" for k, v in sorted(c["statuses"].items()))
        lines.append(
            f"| {c['seq']} | {c['frontend']} | {c['align']} | {c['runs']} | {c['failed']} | {c['lost_frames']} "
            f"| {f(c, 'ate_rmse_m', '{median:.4f}')} | {f(c, 'ate_rmse_m', '{min:.4f}–{max:.4f}')} "
            f"| {f(c, 'ate_median_m', '{median:.4f}')} | {f(c, 'rpe_rmse_m', '{median:.4f}')} "
            f"| {f(c, 'keyframes', '{median:g}')} | {f(c, 'inliers_median', '{median:g}')} "
            f"| {f(c, 'inliers_min', '{min:g}')} "
            f"| {f(c, 'ms_per_frame_median', '{median:.1f}')} | {st} |")
    lines += ["", "Scale drift (estimated / true distance every 10 m of true path, tools/scale_drift.py):", "",
              "| sequence | front end | align | scale of the alignment median | coverage median | segments median "
              "| ratio min (any run) | ratio max (any run) | last / first median |",
              "|---|---|---|---|---|---|---|---|---|"]
    for c in combos:
        g = lambda k, fmt: "—" if c[k] is None else fmt.format(c[k])
        lines.append(
            f"| {c['seq']} | {c['frontend']} | {c['align']} | {f(c, 'align_scale', '{median:.4f}')} "
            f"| {f(c, 'coverage', '{median:.4f}')} | {f(c, 'segments', '{median:g}')} "
            f"| {g('scale_ratio_min', '{:.3f}')} | {g('scale_ratio_max', '{:.3f}')} "
            f"| {f(c, 'scale_last_over_first', '{median:.3f}')} |")
    (out / "summary.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))
    return 0


if __name__ == "__main__":
    sys.exit(main())
