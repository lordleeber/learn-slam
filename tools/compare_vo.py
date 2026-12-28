#!/usr/bin/env python3
"""Compare two batches of scripts/run_vo_euroc.sh run by run (step-13).

Meant for two batches that differ only in --ba-window (local BA off and
on): runs are paired by (sequence, front end, seed), so both sides start
from the same RANSAC draws, and the only difference is what BA changed.
For each pair: ATE RMSE before and after and their ratio (after / before),
RPE, lost frames, coverage, keyframes, ms per frame (median and mean: BA
runs only at keyframes, so it shows in the mean far more than in the
median). Per (sequence, front end): the medians, how many pairs improved
(ratio < 1; a base ATE of 0 gives no ratio), runs without an ATE on either
side, and whether the two batches' meta.json agree on everything but the BA
settings ba_window and ba_max_frames (same_settings; the keys that differ
are listed in settings_differ).

Usage: compare_vo.py --base DIR --test DIR --out-dir DIR
Writes compare.json and compare.md there and prints the table. Exit 0 ok,
2 usage, 3 a batch without run.json files.
"""
import argparse
import json
import statistics
import sys
from pathlib import Path

ORDER = ["orb", "klt", "mono"]
HAS_ATE = ("ok", "lost")
BA_KEYS = ("ba_window", "ba_max_frames")  # what is compared; missing (a batch from before step-13) means 0
IGNORED_META = {*BA_KEYS, "date_utc", "repo_commit", "repo_dirty"}


def stat(values):
    values = [v for v in values if v is not None]
    if not values:
        return None
    return {"median": statistics.median(values), "min": min(values), "max": max(values)}


def load(d):
    recs = {}
    for p in sorted(Path(d).glob("*/*/run*/run.json")):
        r = json.loads(p.read_text())
        recs[(r["seq"], r["frontend"], r.get("seed", r["run"]))] = r
    meta = Path(d) / "meta.json"
    m = json.loads(meta.read_text()) if meta.exists() else {}
    for k in BA_KEYS:
        m.setdefault(k, 0)
    return recs, m


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--base", required=True)
    ap.add_argument("--test", required=True)
    ap.add_argument("--out-dir", required=True)
    a = ap.parse_args(argv)
    base, bmeta = load(a.base)
    test, tmeta = load(a.test)
    for name, recs in (("base", base), ("test", test)):
        if not recs:
            print(f"compare_vo: no run.json under the {name} batch", file=sys.stderr)
            return 3
    differ = sorted(k for k in set(bmeta) | set(tmeta)
                    if k not in IGNORED_META and bmeta.get(k) != tmeta.get(k))
    combos = []
    keys = sorted({k[:2] for k in base} | {k[:2] for k in test},
                  key=lambda k: (k[0], ORDER.index(k[1]) if k[1] in ORDER else 99))
    for seq, fe in keys:
        seeds = sorted({k[2] for k in base if k[:2] == (seq, fe)} | {k[2] for k in test if k[:2] == (seq, fe)})
        runs, unpaired = [], 0
        for s in seeds:
            b, t = base.get((seq, fe, s)), test.get((seq, fe, s))
            if not (b and t and b["status"] in HAS_ATE and t["status"] in HAS_ATE
                    and b.get("ate_rmse_m") is not None and t.get("ate_rmse_m") is not None):
                unpaired += 1
                continue
            runs.append({"seed": s, "ate_base_m": b["ate_rmse_m"], "ate_test_m": t["ate_rmse_m"],
                         "ate_ratio": t["ate_rmse_m"] / b["ate_rmse_m"] if b["ate_rmse_m"] > 0 else None,
                         "rpe_base_m": b.get("rpe_rmse_m"), "rpe_test_m": t.get("rpe_rmse_m"),
                         "lost_base": b.get("lost"), "lost_test": t.get("lost"),
                         "keyframes_base": b.get("keyframes"), "keyframes_test": t.get("keyframes"),
                         "ms_median_base": b.get("ms_per_frame_median"), "ms_median_test": t.get("ms_per_frame_median"),
                         "ms_mean_base": b.get("ms_per_frame_mean"), "ms_mean_test": t.get("ms_per_frame_mean"),
                         "ba_runs_test": t.get("ba_runs")})
        col = lambda k: [r[k] for r in runs]
        combos.append({
            "seq": seq, "frontend": fe, "pairs": len(runs), "unpaired": unpaired,
            "failed_base": sum(1 for k, r in base.items() if k[:2] == (seq, fe) and r["status"] not in HAS_ATE),
            "failed_test": sum(1 for k, r in test.items() if k[:2] == (seq, fe) and r["status"] not in HAS_ATE),
            "improved": sum(r["ate_ratio"] is not None and r["ate_ratio"] < 1 for r in runs),
            "ate_base_m": stat(col("ate_base_m")), "ate_test_m": stat(col("ate_test_m")),
            "ate_ratio": stat(col("ate_ratio")),
            "rpe_base_m": stat(col("rpe_base_m")), "rpe_test_m": stat(col("rpe_test_m")),
            "lost_base": sum(r["lost_base"] or 0 for r in runs), "lost_test": sum(r["lost_test"] or 0 for r in runs),
            "keyframes_base": stat(col("keyframes_base")), "keyframes_test": stat(col("keyframes_test")),
            "ms_median_base": stat(col("ms_median_base")), "ms_median_test": stat(col("ms_median_test")),
            "ms_mean_base": stat(col("ms_mean_base")), "ms_mean_test": stat(col("ms_mean_test")),
            "same_settings": not differ, "runs": runs})
    out = {"tool": "compare_vo", "base": str(a.base), "test": str(a.test),
           "base_ba_window": bmeta["ba_window"], "test_ba_window": tmeta["ba_window"],
           "base_ba_max_frames": bmeta["ba_max_frames"], "test_ba_max_frames": tmeta["ba_max_frames"],
           "settings_differ": differ, "combos": combos}
    od = Path(a.out_dir)
    od.mkdir(parents=True, exist_ok=True)
    (od / "compare.json").write_text(json.dumps(out, indent=2) + "\n")

    def f(c, k, fmt="{median:.4f}"):
        return "—" if c[k] is None else fmt.format(**c[k])

    lines = [f"base: {a.base} (ba_window {bmeta['ba_window']}, ba_max_frames {bmeta['ba_max_frames']}); "
             f"test: {a.test} (ba_window {tmeta['ba_window']}, ba_max_frames {tmeta['ba_max_frames']})"
             + ("" if not differ else f"; SETTINGS DIFFER: {', '.join(differ)}"), "",
             "| sequence | front end | pairs | improved | ATE base median [m] | ATE test median [m] "
             "| ratio median (min–max) | RPE base / test [m] | lost base / test | keyframes base / test "
             "| ms/frame median base / test | ms/frame mean base / test |",
             "|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for c in combos:
        lines.append(
            f"| {c['seq']} | {c['frontend']} | {c['pairs']} | {c['improved']} / {c['pairs']} "
            f"| {f(c, 'ate_base_m')} | {f(c, 'ate_test_m')} | {f(c, 'ate_ratio', '{median:.3f} ({min:.3f}–{max:.3f})')} "
            f"| {f(c, 'rpe_base_m')} / {f(c, 'rpe_test_m')} | {c['lost_base']} / {c['lost_test']} "
            f"| {f(c, 'keyframes_base', '{median:g}')} / {f(c, 'keyframes_test', '{median:g}')} "
            f"| {f(c, 'ms_median_base', '{median:.1f}')} / {f(c, 'ms_median_test', '{median:.1f}')} "
            f"| {f(c, 'ms_mean_base', '{median:.1f}')} / {f(c, 'ms_mean_test', '{median:.1f}')} |")
    (od / "compare.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))
    return 0


if __name__ == "__main__":
    sys.exit(main())
