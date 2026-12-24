"""Spec for tools/eval_traj.py (ROADMAP step-1):

- inputs: an estimate and a ground truth; output ATE RMSE, RPE and a plot;
- the alignment must be given explicitly (no silent default);
- exit codes: 0 ok, 2 usage error, 3 input/data error;
- characterisation: sigma = 5 cm per-axis noise on ground truth gives an
  SE(3)-aligned ATE near 5*sqrt(3) cm; a 30 deg rotation + 2x scale is large
  under SE(3) alignment and < 1 mm under Sim(3).
"""
import json
import math

import numpy as np
import pytest

from conftest import helix, run_tool, write_euroc_gt, write_tum


def evaluate(est, ref, *extra, est_format="tum", ref_format="euroc"):
    return run_tool("eval_traj.py", "--est", est, "--est-format", est_format,
                    "--ref", ref, "--ref-format", ref_format, *extra)


def ok_json(r):
    assert r.returncode == 0, r.stderr
    return json.loads(r.stdout)


def perturb(gt, out, *args):
    r = run_tool("perturb_traj.py", "--ref", gt, "--ref-format", "euroc",
                 "--out", out, *args)
    assert r.returncode == 0, r.stderr
    return out


def test_alignment_must_be_explicit(tmp_path, gt_csv):
    r = evaluate(gt_csv, gt_csv, est_format="euroc")
    assert r.returncode == 2
    assert "--align" in r.stderr


def test_unknown_alignment_is_a_usage_error(tmp_path, gt_csv):
    r = evaluate(gt_csv, gt_csv, "--align", "4dof", est_format="euroc")
    assert r.returncode == 2


def test_identical_trajectory_in_tum_and_euroc_gives_zero_error(tmp_path):
    stamps, xyz, quat = helix()
    gt = write_euroc_gt(tmp_path / "gt.csv", stamps, xyz, quat)
    est = write_tum(tmp_path / "est.tum", stamps, xyz, quat)
    out = ok_json(evaluate(est, gt, "--align", "se3"))
    assert out["n_matched"] == len(stamps)
    assert out["align"] == "se3"
    assert out["ate"]["unit"] == "m"
    assert out["ate"]["rmse"] < 1e-6
    assert out["rpe"]["rmse"] < 1e-6
    for key in ("rmse", "mean", "median", "std", "min", "max"):
        assert key in out["ate"] and key in out["rpe"]


def test_noise_5cm_gives_ate_near_5_sqrt3_cm(tmp_path, gt_csv):
    ates = []
    for seed in range(10):
        est = perturb(gt_csv, tmp_path / f"n{seed}.tum",
                      "--noise-sigma", "0.05", "--seed", str(seed))
        ates.append(ok_json(evaluate(est, gt_csv, "--align", "se3"))["ate"]["rmse"])
    expected = 0.05 * math.sqrt(3)
    assert abs(np.median(ates) - expected) / expected < 0.03, ates
    assert len(set(ates)) == 10  # different seeds really differ


def test_rotation_and_scale_needs_sim3(tmp_path, gt_csv):
    est = perturb(gt_csv, tmp_path / "sim.tum", "--rotate-deg", "30", "--scale", "2")
    se3 = ok_json(evaluate(est, gt_csv, "--align", "se3"))
    sim3 = ok_json(evaluate(est, gt_csv, "--align", "sim3"))
    assert se3["ate"]["rmse"] > 0.5
    assert sim3["ate"]["rmse"] < 1e-3
    assert sim3["align_scale"] == pytest.approx(0.5, rel=1e-6)
    assert se3["align_scale"] == 1.0


def test_no_alignment_reports_raw_offset(tmp_path):
    stamps, xyz, quat = helix(n=400)
    gt = write_euroc_gt(tmp_path / "gt.csv", stamps, xyz, quat)
    est = write_tum(tmp_path / "est.tum", stamps, xyz + [1.0, 0.0, 0.0], quat)
    out = ok_json(evaluate(est, gt, "--align", "none"))
    assert out["ate"]["rmse"] == pytest.approx(1.0, abs=1e-6)


def test_missing_file_is_exit_3(tmp_path, gt_csv):
    r = evaluate(tmp_path / "nope.tum", gt_csv, "--align", "se3")
    assert r.returncode == 3


def test_no_time_overlap_is_exit_3(tmp_path):
    stamps, xyz, quat = helix(n=400)
    gt = write_euroc_gt(tmp_path / "gt.csv", stamps, xyz, quat)
    est = write_tum(tmp_path / "est.tum", stamps + 1000 * 10**9, xyz, quat)
    r = evaluate(est, gt, "--align", "se3")
    assert r.returncode == 3
    assert "match" in r.stderr.lower()


def test_plot_dir_gets_trajectory_plot_and_json(tmp_path):
    stamps, xyz, quat = helix(n=400)
    gt = write_euroc_gt(tmp_path / "gt.csv", stamps, xyz, quat)
    est = write_tum(tmp_path / "est.tum", stamps, xyz, quat)
    plots = tmp_path / "plots"
    out = ok_json(evaluate(est, gt, "--align", "se3", "--out-dir", plots))
    assert (plots / "trajectory_xy.png").stat().st_size > 1000
    assert json.loads((plots / "metrics.json").read_text()) == out


def test_rpe_segments_are_measured_on_the_reference_path(tmp_path, gt_csv):
    # "RPE per 1 m" must mean 1 m of REAL travel (the ground truth). If the
    # pairs were chosen on the estimate's own path, a noisy estimate racks up
    # 1 m of jitter within a few frames and RPE would compare poses only
    # milliseconds apart. So the number of 1 m segments must follow the
    # reference path length, whatever the noise.
    stamps, xyz, quat = helix()
    ref_len = float(np.sum(np.linalg.norm(np.diff(xyz, axis=0), axis=1)))
    est = perturb(gt_csv, tmp_path / "n.tum", "--noise-sigma", "0.05", "--seed", "0")
    out = ok_json(evaluate(est, gt_csv, "--align", "se3"))
    assert out["rpe"]["pairs_from"] == "reference"
    assert 0.8 * ref_len <= out["rpe"]["n_pairs"] <= 1.05 * ref_len, (out["rpe"], ref_len)


def test_path_shorter_than_rpe_delta_is_exit_3(tmp_path, gt_csv):
    # review finding: evo raises FilterException (not MetricsException) when
    # no segment of --rpe-delta metres exists; that is a data error, exit 3.
    r = evaluate(gt_csv, gt_csv, "--align", "se3", "--rpe-delta", "100000",
                 est_format="euroc")
    assert r.returncode == 3, r.stderr
    assert "rpe" in r.stderr.lower()


def test_euroc_with_float_seconds_stamps_is_exit_3(tmp_path):
    # review finding: a EuRoC CSV whose first column is seconds (float), not
    # integer nanoseconds, is an input error, not a traceback.
    stamps, xyz, quat = helix(n=50)
    gt = write_euroc_gt(tmp_path / "gt.csv", stamps, xyz, quat)
    lines = gt.read_text().splitlines()
    fixed = [lines[0]] + [f"{int(l.split(',')[0]) / 1e9:.6f}," + l.split(",", 1)[1]
                          for l in lines[1:]]
    gt.write_text("\n".join(fixed) + "\n")
    r = evaluate(gt, gt, "--align", "se3", est_format="euroc")
    assert r.returncode == 3, r.stderr
    assert "Traceback" not in r.stderr
