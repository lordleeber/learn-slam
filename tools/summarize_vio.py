#!/usr/bin/env python3
"""Summarise a scripts/run_openvins_euroc.sh batch (step-15): per sequence,
how many runs finished, the ATE (SE(3) alignment, as the batch evaluated
it), the per-frame time, when OpenVINS initialised and, for a batch with a
calibration error, where its online calibration ended up.

Writes <batch>/summary.json and <batch>/summary.md and prints the table.
Usage: summarize_vio.py --batch DIR
Exit: 0 written, 1 no meta.json or no run, 2 usage.
"""
import argparse
import json
import statistics
import sys
from pathlib import Path


def stat(v):
    v = [x for x in v if x is not None]
    return {"median": None, "min": None, "max": None, "n": 0} if not v else \
        {"median": statistics.median(v), "min": min(v), "max": max(v), "n": len(v)}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--batch", required=True, type=Path)
    a = ap.parse_args(argv)
    try:
        meta = json.loads((a.batch / "meta.json").read_text())
    except (OSError, ValueError) as e:
        print(f"summarize_vio: {a.batch}: no readable meta.json ({e})", file=sys.stderr)
        return 1
    combos = []
    for seq in meta["seqs"].split():
        rs = [json.loads(p.read_text()) for p in sorted((a.batch / seq).glob("run*/run.json"),
                                                         key=lambda p: int(p.parent.name[3:]))]
        if not rs:
            continue
        ok = [r for r in rs if r["status"] == "ok"]
        g = lambda k, src=ok: [r.get(k) for r in src]
        combos.append({"seq": seq, "runs": len(rs), "ok": len(ok),
                       "statuses": {s: sum(r["status"] == s for r in rs) for s in sorted({r["status"] for r in rs})},
                       "ate_m": stat(g("ate_m")), "ate_max_m": stat(g("ate_max_m")), "rpe_m": stat(g("rpe_m")),
                       "ms_per_frame_median": stat(g("ms_per_frame_median")),
                       "ms_per_frame_mean": stat(g("ms_per_frame_mean")),
                       "ms_per_frame_max": stat(g("ms_per_frame_max")),
                       "ms_per_frame_initialized_median": stat(g("ms_per_frame_initialized_median")),
                       "ms_per_frame_initialized_mean": stat(g("ms_per_frame_initialized_mean")),
                       "init_after_s": stat(g("init_after_s")),
                       "dt_config_err_s": stat(g("dt_config_err_s")), "dt_end_err_s": stat(g("dt_end_err_s")),
                       "rot_config_err_deg": stat(g("rot_config_err_deg")), "rot_end_err_deg": stat(g("rot_end_err_deg"))})
    if not combos:
        print(f"summarize_vio: {a.batch}: no run.json", file=sys.stderr)
        return 1
    (a.batch / "summary.json").write_text(json.dumps({"meta": meta, "combos": combos}, indent=2) + "\n")
    f = lambda s, k="median", fmt="{:.4f}": "—" if s[k] is None else fmt.format(s[k])
    err = f"time offset {meta['dt_s']} s, rig rotation {meta['rot_deg']} deg about IMU {meta['rot_axis']}" \
        if meta["dt_s"] or meta["rot_deg"] else "calibration as given"
    err += ", online calibration " + meta.get("online_calib", "on")
    lines = [f"OpenVINS stereo + IMU, {err}; ATE after SE(3) alignment", "",
             "| sequence | runs ok | ATE median (min–max) [m] | ms/frame median (all / initialised) "
             "| ms/frame mean (all / initialised) | init after [s] | dt error end [ms] | rotation error end [deg] |",
             "|---|---|---|---|---|---|---|---|"]
    for c in combos:
        dt = c["dt_end_err_s"]
        lines.append(f"| {c['seq']} | {c['ok']}/{c['runs']} | {f(c['ate_m'])} ({f(c['ate_m'], 'min')}–{f(c['ate_m'], 'max')}) "
                     f"| {f(c['ms_per_frame_median'], fmt='{:.1f}')} / {f(c['ms_per_frame_initialized_median'], fmt='{:.1f}')} "
                     f"| {f(c['ms_per_frame_mean'], fmt='{:.1f}')} / {f(c['ms_per_frame_initialized_mean'], fmt='{:.1f}')} "
                     f"| {f(c['init_after_s'], fmt='{:.1f}')} "
                     f"| {'—' if dt['median'] is None else '{:.2f}'.format(1000 * dt['median'])} "
                     f"| {f(c['rot_end_err_deg'], fmt='{:.2f}')} |")
    (a.batch / "summary.md").write_text("\n".join(lines) + "\n")
    print("\n".join(lines))
    return 0


if __name__ == "__main__":
    sys.exit(main())
