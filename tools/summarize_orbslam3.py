#!/usr/bin/env python3
"""Summarise the runs of scripts/run_orbslam3_euroc.sh into one table.

Reads every <out>/<seq>/<mode>/run<i>/run.json and writes
  <out>/summary.json   {"combos": [...]} one entry per (seq, mode)
  <out>/summary.md     the same as a Markdown table, for docs/baseline.md

Per (seq, mode): number of runs, number FAILED (runs without an ATE:
timeout, crash, no_trajectory, eval_failed), the count of every status,
and median / min / max over the runs that have an ATE of: ATE RMSE [m],
RPE RMSE over 1 m [m], Sim(3)/SE(3) scale, coverage (poses saved / frames
in ORB-SLAM3's timestamps file), number of maps in the atlas and wall time.
A combination where every run failed has null statistics.
Exit codes: 0 ok, 3 no run.json found.
"""
import argparse
import json
import statistics
import sys
from collections import Counter
from pathlib import Path

MODE_ORDER = ["mono", "stereo", "mono_inertial", "stereo_inertial"]
HAS_ATE = ("ok", "crash_after_save")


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
        print(f"summarize_orbslam3: no run.json under {out}", file=sys.stderr)
        return 3
    groups = {}
    for r in recs:
        groups.setdefault((r["seq"], r["mode"]), []).append(r)
    combos = []
    for (seq, mode) in sorted(groups, key=lambda k: (k[0], MODE_ORDER.index(k[1])
                                                     if k[1] in MODE_ORDER else 99)):
        rs = sorted(groups[(seq, mode)], key=lambda r: r["run"])
        good = [r for r in rs if r["status"] in HAS_ATE]
        combos.append({
            "seq": seq, "mode": mode,
            "reference": rs[0]["reference"], "align": rs[0]["align"],
            "runs": len(rs), "failed": len(rs) - len(good),
            "statuses": dict(Counter(r["status"] for r in rs)),
            "ate_rmse_m": stat([r.get("ate_rmse_m") for r in good]),
            "ate_rmse_m_all": [r.get("ate_rmse_m") for r in rs],
            "rpe_rmse_m": stat([r.get("rpe_rmse_m") for r in good]),
            "scale": stat([r.get("scale") for r in good]),
            "coverage": stat([r["coverage"] for r in good]),
            "n_maps": stat([r["n_maps"] for r in good]),
            "wall_s": stat([r["wall_s"] for r in rs]),
        })
    (out / "summary.json").write_text(json.dumps({"combos": combos}, indent=2) + "\n")

    def f(s, key, fmt):
        return "—" if s[key] is None else fmt.format(**s[key])

    lines = [
        "| sequence | mode | align / ref | runs | failed | ATE median [m] | ATE min–max [m] "
        "| RPE 1 m median [m] | coverage median | maps median | statuses |",
        "|---|---|---|---|---|---|---|---|---|---|---|",
    ]
    for c in combos:
        st = ", ".join(f"{k} {v}" for k, v in sorted(c["statuses"].items()))
        lines.append(
            f"| {c['seq']} | {c['mode']} | {c['align']} / {c['reference']} | {c['runs']} "
            f"| {c['failed']} | {f(c, 'ate_rmse_m', '{median:.4f}')} "
            f"| {f(c, 'ate_rmse_m', '{min:.4f}–{max:.4f}')} "
            f"| {f(c, 'rpe_rmse_m', '{median:.4f}')} | {f(c, 'coverage', '{median:.3f}')} "
            f"| {f(c, 'n_maps', '{median:g}')} | {st} |")
    (out / "summary.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))
    return 0


if __name__ == "__main__":
    sys.exit(main())
