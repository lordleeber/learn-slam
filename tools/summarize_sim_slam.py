#!/usr/bin/env python3
"""summarize_sim_slam.py — one table for a step-16 batch.

Reads <batch>/<source>/<mode>/run<i>/run.json (status and the eval.json of
tools/eval_sim_slam.py inside "eval"); a source is a replayed bag or, for
the live batch, "live". For every mode over all sources, and for every
(source, mode): runs, ok, statuses, and median / min / max over the ok runs
of the final and online ATE (SE(3)), the subscriber's coverage, and the
per-run median and p95 latency in wall and simulated time.
Writes <batch>/summary.json and summary.md.
A live batch (scripts/run_sitl_gps_square.sh --slam) keeps its runs in
run<i>/slam/run.json: --glob 'run*/slam/run.json' --kind live.
Usage: summarize_sim_slam.py --batch DIR [--glob PATTERN] [--kind NAME]
Exit: 0 written, 1 no run in the batch, 2 usage error.
"""
import argparse
import json
import statistics
import sys
from collections import Counter, defaultdict
from pathlib import Path


def stat(v):
    v = [x for x in v if x is not None]
    if not v:
        return None
    return {"median": statistics.median(v), "min": min(v), "max": max(v), "n": len(v)}


def get(d, *path):
    for p in path:
        if d is None:
            return None
        d = d.get(p)
    return d


def summarize(runs):
    ok = [r for r in runs if r["status"] == "ok"]
    e = [r.get("eval") or {} for r in ok]
    return {"runs": len(runs), "ok": len(ok), "statuses": dict(sorted(Counter(r["status"] for r in runs).items())),
            "final_ate_m": stat([get(x, "final", "ate_rmse_m") for x in e]),
            "final_ate_max_m": stat([get(x, "final", "ate_max_m") for x in e]),
            "online_ate_m": stat([get(x, "online", "ate_rmse_m") for x in e]),
            "online_last_ate_m": stat([get(x, "online_last", "ate_rmse_m") for x in e]),
            "coverage": stat([get(x, "subscriber", "coverage") for x in e]),
            "latency_ms_median": stat([get(x, "subscriber", "latency_ms", "median") for x in e]),
            "latency_ms_p95": stat([get(x, "subscriber", "latency_ms", "p95") for x in e]),
            "latency_ms_max": stat([get(x, "subscriber", "latency_ms", "max") for x in e]),
            "latency_sim_ms_median": stat([get(x, "subscriber", "latency_sim_ms", "median") for x in e]),
            "latency_sim_ms_p95": stat([get(x, "subscriber", "latency_sim_ms", "p95") for x in e]),
            "latency_sim_ms_max": stat([get(x, "subscriber", "latency_sim_ms", "max") for x in e]),
            "jumps": stat([get(x, "subscriber", "jumps", "count") for x in e]),
            "odom_received_over_published": stat([get(x, "transport", "ratio") for x in e]),
            "images_received_by_node": stat([(get(x, "node", "rx_cam0") / get(x, "subscriber", "frames"))
                                             if get(x, "node", "rx_cam0") is not None and get(x, "subscriber", "frames")
                                             else None for x in e]),
            "track_ms_median": stat([get(x, "node", "track_ms", "median") for x in e])}


def f(s, fmt="{:.3f}"):
    if s is None:
        return "—"
    if s["min"] == s["max"]:
        return fmt.format(s["median"])
    return f"{fmt.format(s['median'])} ({fmt.format(s['min'])}–{fmt.format(s['max'])})"


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--batch", required=True, type=Path)
    ap.add_argument("--glob", default="*/*/run*/run.json")
    ap.add_argument("--kind", help="what the batch is, for the title (default: meta.json's kind)")
    try:
        a = ap.parse_args(argv)
    except SystemExit as e:
        return 2 if e.code else 0
    runs = []
    for p in sorted(a.batch.glob(a.glob)):
        try:
            runs.append(json.loads(p.read_text()))
        except ValueError:
            runs.append({"source": "?", "mode": "?", "status": "unreadable"})
    if not runs:
        print(f"error: no run.json under {a.batch}", file=sys.stderr)
        return 1
    by_mode, by_src = defaultdict(list), defaultdict(lambda: defaultdict(list))
    for r in runs:
        by_mode[r["mode"]].append(r)
        by_src[r["source"]][r["mode"]].append(r)
    meta = {}
    try:
        meta = json.loads((a.batch / "meta.json").read_text())
    except (OSError, ValueError):
        pass
    if a.kind:
        meta = dict(meta, kind=a.kind)
    s = {"meta": meta, "align": "se3",
         "modes": {m: summarize(v) for m, v in sorted(by_mode.items())},
         "sources": {src: {m: summarize(v) for m, v in sorted(ms.items())} for src, ms in sorted(by_src.items())}}
    (a.batch / "summary.json").write_text(json.dumps(s, indent=2) + "\n")
    L = [f"# ORB-SLAM3 on Gazebo ({meta.get('kind', 'batch')}): ATE after SE(3) alignment against the Gazebo truth", "",
         "Median (min–max) over the ok runs. Latency: odometry arrival − image arrival at the recorder (wall), "
         "and recorder's simulated time − image stamp (sim).", "",
         "| mode | source | runs ok | final ATE [m] | online ATE [m] | coverage | latency median [ms] | latency p95 [ms] | sim latency median [ms] |",
         "|---|---|---|---|---|---|---|---|---|"]
    def row(m, src, x):
        return (f"| {m} | {src} | {x['ok']}/{x['runs']} | {f(x['final_ate_m'])} | {f(x['online_ate_m'])} | "
                f"{f(x['coverage'])} | {f(x['latency_ms_median'], '{:.0f}')} | {f(x['latency_ms_p95'], '{:.0f}')} | "
                f"{f(x['latency_sim_ms_median'], '{:.0f}')} |")
    for m, x in s["modes"].items():
        L.append(row(m, "all", x))
        for src in s["sources"]:
            if m in s["sources"][src] and len(s["sources"]) > 1:
                L.append(row(m, src, s["sources"][src][m]))
    (a.batch / "summary.md").write_text("\n".join(L) + "\n")
    print("\n".join(L))
    return 0


if __name__ == "__main__":
    sys.exit(main())
