#!/usr/bin/env python3
"""Summarise scripts/run_ros2_euroc.sh runs and compare with the step-2 baseline.

Reads <out>/<seq>/<mode>/run<i>/run.json, writes <out>/summary.json and
<out>/summary.md. Per (seq, mode):
  runs, failed (runs without an online ATE), statuses;
  online ATE  = the trajectory the SUBSCRIBER received (what a downstream
                consumer gets, one pose per tracked frame, as estimated then);
  online last-segment ATE = the received poses after the last map change
                (one world frame), with the fraction of poses it covers;
  jumps       = steps > 0.5 m in the received stream; jumps_unmarked =
                those with no map change in the 2 s before them;
  final ATE   = what the node's ORB-SLAM3 saved at shutdown (f_traj.txt,
                after loop closure / BA: the step-2 kind of number);
  subscriber coverage (received / frames in the bag), latency;
  step2       = the same combination from --baseline;
  verdict     = ROADMAP rule 6 on the ONLINE median: "consistent" if it is
                within the baseline's min..max or within 0.01 m of the
                baseline median, else "not_consistent"; "no_data" without runs
                that have an ATE.
Exit: 0 ok, 3 no run.json found.
"""
import argparse
import json
import statistics
import sys
from collections import Counter
from pathlib import Path

MODE_ORDER = ["mono", "stereo", "mono_inertial", "stereo_inertial"]
TOL_M = 0.01


def stat(values):
    values = [v for v in values if v is not None]
    if not values:
        return None
    return {"median": statistics.median(values), "min": min(values), "max": max(values)}


def verdict(new, base):
    if new is None or base is None:
        return "no_data"
    m = new["median"]
    if base["min"] <= m <= base["max"] or abs(m - base["median"]) <= TOL_M:
        return "consistent"
    return "not_consistent"


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--out-dir", required=True, type=Path)
    ap.add_argument("--baseline", required=True, type=Path)
    a = ap.parse_args(argv)
    recs = [json.loads(p.read_text()) for p in sorted(a.out_dir.glob("*/*/run*/run.json"))]
    if not recs:
        print(f"summarize_ros2_euroc: no run.json under {a.out_dir}", file=sys.stderr)
        return 3
    base = {(c["seq"], c["mode"]): c for c in json.loads(a.baseline.read_text())["combos"]}
    groups = {}
    for r in recs:
        groups.setdefault((r["seq"], r["mode"]), []).append(r)
    combos = []
    for key in sorted(groups, key=lambda k: (k[0], MODE_ORDER.index(k[1]) if k[1] in MODE_ORDER else 99)):
        rs = sorted(groups[key], key=lambda r: r["run"])
        good = [r for r in rs if r.get("online", {}).get("ate_rmse_m") is not None]
        sub = [r["subscriber"] for r in rs if r.get("subscriber")]
        online = stat([r["online"]["ate_rmse_m"] for r in good])
        b = base.get(key)
        combos.append({
            "seq": key[0], "mode": key[1], "runs": len(rs), "failed": len(rs) - len(good),
            "statuses": dict(Counter(r["status"] for r in rs)),
            "online": {"ate_rmse_m": online,
                       "ate_rmse_m_all": [r.get("online", {}).get("ate_rmse_m") for r in rs],
                       "rpe_rmse_m": stat([r["online"].get("rpe_rmse_m") for r in good])},
            "online_last_segment": {
                "ate_rmse_m": stat([r.get("online_last_segment", {}).get("ate_rmse_m") for r in rs]),
                "fraction": stat([(s.get("last_segment") or {}).get("fraction") for s in sub])},
            "jumps": stat([(s.get("jumps") or {}).get("count") for s in sub]),
            "jumps_unmarked": stat([(s.get("jumps") or {}).get("unmarked") for s in sub]),
            "map_changes": stat([len((r.get("node") or {}).get("map_changes", [])) for r in rs if r.get("node")]),
            "final": {"ate_rmse_m": stat([r.get("final", {}).get("ate_rmse_m") for r in rs]),
                      "ate_rmse_m_all": [r.get("final", {}).get("ate_rmse_m") for r in rs]},
            "coverage": stat([s["coverage"] for s in sub]),
            "received": stat([s["received"] for s in sub]),
            "rate_hz": stat([s["rate_hz"] for s in sub]),
            "latency_median_ms": stat([(s.get("latency_ms") or {}).get("median") for s in sub]),
            "latency_max_ms": stat([(s.get("latency_ms") or {}).get("max") for s in sub]),
            "monotonic_all": all(s["stamps_monotonic"] for s in sub) if sub else None,
            "step2": None if b is None else {"ate_rmse_m": b["ate_rmse_m"], "failed": b["failed"],
                                             "runs": b["runs"]},
            "verdict": verdict(online, None if b is None else b["ate_rmse_m"]),
            "verdict_final": verdict(stat([r.get("final", {}).get("ate_rmse_m") for r in rs]),
                                     None if b is None else b["ate_rmse_m"]),
        })
    (a.out_dir / "summary.json").write_text(json.dumps({"combos": combos}, indent=2) + "\n")

    def g(s, k="median", fmt="{:.4f}"):
        return "—" if s is None or s.get(k) is None else fmt.format(s[k])

    lines = ["| sequence | mode | runs | failed | online ATE median (min–max) [m] "
             "| online after last map change: ATE median [m] (share of poses) "
             "| final ATE median [m] | step-2 ATE median (min–max) [m] | rule 6 (online / final) "
             "| coverage min | jumps > 0.5 m (median) | latency median [ms] |",
             "|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for c in combos:
        on, s2 = c["online"]["ate_rmse_m"], (c["step2"] or {}).get("ate_rmse_m")
        lines.append(
            f"| {c['seq']} | {c['mode']} | {c['runs']} | {c['failed']} "
            f"| {g(on)} ({g(on, 'min')}–{g(on, 'max')}) "
            f"| {g(c['online_last_segment']['ate_rmse_m'])} ({g(c['online_last_segment']['fraction'], 'median', '{:.2f}')}) "
            f"| {g(c['final']['ate_rmse_m'])} "
            f"| {g(s2)} ({g(s2, 'min')}–{g(s2, 'max')}) | {c['verdict']} / {c['verdict_final']} "
            f"| {g(c['coverage'], 'min', '{:.3f}')} | {g(c['jumps'], 'median', '{:g}')} "
            f"| {g(c['latency_median_ms'], 'median', '{:.1f}')} |")
    (a.out_dir / "summary.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))
    return 0


if __name__ == "__main__":
    sys.exit(main())
