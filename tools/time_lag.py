#!/usr/bin/env python3
"""How far in time is an estimate from the truth?

lag > 0 means the estimate LEADS: est(t) lies closest to truth(t + lag).
Every lag in the grid is tried; the one with the smallest median horizontal
error wins. Used in step-5 to explain step-4's ~0.12 s lead (EKF2_GPS_DELAY).

Usage: time_lag.py RUN_DIR [--min -0.3] [--max 0.3] [--step 0.002]
RUN_DIR holds est.csv (t_s,x,y,z) and truth.csv (t_s,x_ekf,y_ekf,z_ekf),
as written by sitl_gps_report.py / sitl_ev_report.py.
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import gps_truth_error as gte  # noqa: E402


def errors_at(t_est, xy_est, t_truth, xy_truth, lag, max_gap_s=0.1):
    return gte.horizontal_error(np.asarray(t_est, float) + lag, xy_est, t_truth, xy_truth, max_gap_s)


def best_lag(t_est, xy_est, t_truth, xy_truth, lags):
    best = None
    for lag in lags:
        e = errors_at(t_est, xy_est, t_truth, xy_truth, float(lag))["errors"]
        if len(e) == 0:
            continue
        m = float(np.median(e))
        if best is None or m < best[1]:
            best = (float(lag), m, e)
    if best is None:
        raise ValueError("no lag in the grid leaves any estimate inside the truth's time span")
    zero = errors_at(t_est, xy_est, t_truth, xy_truth, 0.0)["errors"]
    return {"lag_s": round(best[0], 6), "at_zero": gte.stats(zero), "at_best": gte.stats(best[2])}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run_dir", type=Path)
    ap.add_argument("--min", type=float, default=-0.3)
    ap.add_argument("--max", type=float, default=0.3)
    ap.add_argument("--step", type=float, default=0.002)
    a = ap.parse_args(argv)
    for f in ("est.csv", "truth.csv"):
        if not (a.run_dir / f).is_file():
            sys.exit(f"time_lag: {a.run_dir / f} not found (run the report tool first)")
    est = gte.load_csv(a.run_dir / "est.csv", ["t_s", "x", "y"])
    gt = gte.load_csv(a.run_dir / "truth.csv", ["t_s", "x_ekf", "y_ekf"])
    lags = np.arange(a.min, a.max + a.step / 2, a.step)
    r = best_lag(est["t_s"], np.c_[est["x"], est["y"]], gt["t_s"], np.c_[gt["x_ekf"], gt["y_ekf"]], lags)
    print(json.dumps(r, indent=1))


if __name__ == "__main__":
    main()
