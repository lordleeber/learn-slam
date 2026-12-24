#!/usr/bin/env python3
"""Evaluate an estimated trajectory against ground truth with evo.

Every SLAM step in this repo reports accuracy through this one tool, so its
behaviour is pinned down once (docs/baseline.md, step-1) and reused.

What it does, in order:
  1. read --est and --ref (TUM or EuRoC ground-truth CSV, see trajio.py);
  2. associate poses by timestamp: nearest stamp within --t-max-diff seconds
     (evo.core.sync.associate_trajectories); unmatched poses are dropped;
  3. align the estimate to the reference with the method given by --align.
     There is deliberately NO default: a number without its alignment is
     not comparable (SE(3) hides a constant offset, Sim(3) also hides scale):
       none -> no alignment (evo CLI: no -a)
       se3  -> rotation + translation, Umeyama (evo CLI: -a)
       sim3 -> rotation + translation + scale (evo CLI: -as)
  4. ATE: translation error after alignment (evo APE, translation part) [m];
  5. RPE: translation error over --rpe-delta metres of travelled path
     (evo RPE, translation part, delta unit = m) [m]; RPE does not depend
     on the global alignment except through the Sim(3) scale. The segments
     are cut on the REFERENCE path (pairs_from_reference=True): evo's
     default cuts them on the estimate's own path, and a noisy estimate
     accumulates "1 m" of jitter within a few frames (EuRoC V1_02 with
     5 cm noise: 1767 segments instead of 75), so RPE would compare poses
     milliseconds apart instead of 1 m of real travel.
Result: one JSON object on stdout; with --out-dir also metrics.json and
trajectory_xy.png (top view of reference vs aligned estimate).

Exit codes: 0 ok, 2 usage error, 3 input/data error (missing file, bad
format, no poses matched in time, too few poses to align).
"""
import argparse
import json
import sys
from pathlib import Path

import evo
from evo.core import filters, metrics, sync
from evo.core.units import Unit

import trajio

ALIGN = {"none": None, "se3": False, "sim3": True}  # value = correct_scale


def stats(metric):
    s = metric.get_all_statistics()
    return {k: float(s[k]) for k in ("rmse", "mean", "median", "std", "min", "max")}


def plot_xy(path, ref, est, title):
    import matplotlib
    matplotlib.use("Agg")  # no display needed (headless runs, CI)
    import matplotlib.pyplot as plt

    fig, ax = plt.subplots(figsize=(7, 6), dpi=110)
    ax.plot(ref.positions_xyz[:, 0], ref.positions_xyz[:, 1], "-", lw=1.5,
            color="#555555", label="reference")
    ax.plot(est.positions_xyz[:, 0], est.positions_xyz[:, 1], "-", lw=1.0,
            color="#1f77b4", label="estimate (aligned)")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_title(title)
    ax.axis("equal")
    ax.legend()
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--est", required=True)
    ap.add_argument("--est-format", required=True, choices=trajio.FORMATS)
    ap.add_argument("--ref", required=True)
    ap.add_argument("--ref-format", required=True, choices=trajio.FORMATS)
    ap.add_argument("--align", required=True, choices=sorted(ALIGN),
                    help="none | se3 (evo -a) | sim3 (evo -as); no default on purpose")
    ap.add_argument("--t-max-diff", type=float, default=0.01,
                    help="max timestamp difference for association [s] (default 0.01)")
    ap.add_argument("--t-offset", type=float, default=0.0,
                    help="seconds added to estimate stamps before association")
    ap.add_argument("--rpe-delta", type=float, default=1.0,
                    help="RPE segment length [m] (default 1.0)")
    ap.add_argument("--out-dir", help="also write metrics.json and trajectory_xy.png here")
    a = ap.parse_args(argv)

    try:
        est, _ = trajio.read(a.est, a.est_format)
        ref, _ = trajio.read(a.ref, a.ref_format)
    except trajio.TrajectoryInputError as e:
        print(f"eval_traj: {e}", file=sys.stderr)
        return 3

    try:
        ref_m, est_m = sync.associate_trajectories(
            ref, est, max_diff=a.t_max_diff, offset_2=a.t_offset)
    except sync.SyncException as e:
        print(f"eval_traj: no poses could be matched in time "
              f"(--t-max-diff {a.t_max_diff} s, --t-offset {a.t_offset} s): {e}",
              file=sys.stderr)
        return 3
    if est_m.num_poses < 3:
        print(f"eval_traj: only {est_m.num_poses} poses matched; need >= 3 to align",
              file=sys.stderr)
        return 3

    scale = 1.0
    correct_scale = ALIGN[a.align]
    if correct_scale is not None:
        # align() returns (R, t, s): est is transformed in place onto ref.
        _, _, scale = est_m.align(ref_m, correct_scale=correct_scale)

    ape = metrics.APE(metrics.PoseRelation.translation_part)
    ape.process_data((ref_m, est_m))
    rpe = metrics.RPE(metrics.PoseRelation.translation_part, delta=a.rpe_delta,
                      delta_unit=Unit.meters, all_pairs=False,
                      pairs_from_reference=True)  # see step 5 in the docstring
    try:
        # evo raises FilterException when no segment of --rpe-delta exists
        rpe.process_data((ref_m, est_m))
        if len(rpe.error) == 0:
            raise metrics.MetricsException("no RPE segments")
        rpe_stats = stats(rpe)
    except (metrics.MetricsException, filters.FilterException) as e:
        print(f"eval_traj: RPE failed (path shorter than --rpe-delta?): {e}",
              file=sys.stderr)
        return 3

    result = {
        "tool": "eval_traj",
        "evo_version": evo.__version__,
        "est": str(a.est),
        "ref": str(a.ref),
        "align": a.align,
        "t_max_diff": a.t_max_diff,
        "t_offset": a.t_offset,
        "n_est": est.num_poses,
        "n_ref": ref.num_poses,
        "n_matched": est_m.num_poses,
        "align_scale": float(scale),
        "ate": {"unit": "m", **stats(ape)},
        "rpe": {"unit": "m", "delta": a.rpe_delta, "delta_unit": "m",
                "pairs_from": "reference", "n_pairs": len(rpe.error), **rpe_stats},
    }
    text = json.dumps(result, indent=2)
    if a.out_dir:
        out = Path(a.out_dir)
        out.mkdir(parents=True, exist_ok=True)
        (out / "metrics.json").write_text(text + "\n")
        plot_xy(out / "trajectory_xy.png", ref_m, est_m,
                f"align={a.align}  ATE rmse={result['ate']['rmse']:.4f} m")
    print(text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
