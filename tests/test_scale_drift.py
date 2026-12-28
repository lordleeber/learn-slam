"""Spec for tools/scale_drift.py (ROADMAP step-12: monocular scale drift).

"Estimated distance / true distance every 10 m": after one global alignment
(Sim(3) for a monocular estimate, SE(3) for a metric one), the path is cut
into consecutive pieces of 10 m of TRUE path length, and for each piece the
estimated path length over the same time span is divided by the true one.
1.0 everywhere means no scale drift.
"""
import json
import math
import sys

import numpy as np
import pytest

from conftest import TOOLS, helix, run, write_tum


def long_helix():
    return helix(n=8000, rate_hz=200.0)  # 40 s, ~36.9 m


def tool(*args):
    return run([sys.executable, TOOLS / "scale_drift.py", *map(str, args)])


def go(tmp_path, est_xyz, align, *extra):
    stamps, xyz, quat = long_helix()
    ref, est = tmp_path / "ref.tum", tmp_path / "est.tum"
    write_tum(ref, stamps, xyz, quat)
    write_tum(est, stamps, est_xyz, quat)
    p = tool("--est", est, "--est-format", "tum", "--ref", ref, "--ref-format", "tum", "--align", align, *extra)
    assert p.returncode == 0, p.stderr
    return json.loads(p.stdout), stamps, xyz


def test_a_scaled_rotated_copy_has_ratio_one_after_sim3(tmp_path):
    stamps, xyz, quat = long_helix()
    c, s = math.cos(0.8), math.sin(0.8)
    R = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    est = 0.3 * xyz @ R.T + [1, 2, 3]
    r, _, _ = go(tmp_path, est, "sim3")
    assert r["align"] == "sim3" and abs(r["align_scale"] - 1 / 0.3) < 1e-6
    assert r["n_segments"] == 3 and r["segment_m"] == 10
    for seg in r["segments"]:
        assert abs(seg["gt_m"] - 10) < 0.5 and abs(seg["ratio"] - 1) < 1e-6
    assert [seg["index"] for seg in r["segments"]] == [0, 1, 2]
    assert r["segments"][0]["start_m"] == 0 and r["partial_m"] > 0
    assert abs(r["ratio"]["median"] - 1) < 1e-6


def test_scale_that_grows_with_time_shows_in_the_curve(tmp_path):
    stamps, xyz, quat = long_helix()
    t = (stamps - stamps[0]) / 1e9
    k = 1 + 0.02 * t  # the estimate's steps get 2% longer every second
    est = np.vstack([xyz[:1], xyz[:1] + np.cumsum(np.diff(xyz, axis=0) * k[1:, None], axis=0)])
    r, _, _ = go(tmp_path, est, "se3")
    ratios = [seg["ratio"] for seg in r["segments"]]
    assert ratios == sorted(ratios) and ratios[-1] > ratios[0] * 1.15
    # each piece: the mean of k over its time span (the path is ~uniform in speed)
    for seg in r["segments"]:
        want = 1 + 0.02 * 0.5 * (seg["t_start_s"] + seg["t_end_s"])
        assert abs(seg["ratio"] - want) < 0.01, (seg, want)
    # sim3 takes out one global scale: the shape of the curve stays
    r3, _, _ = go(tmp_path, est, "sim3")
    s3 = [seg["ratio"] for seg in r3["segments"]]
    assert abs(s3[-1] / s3[0] - ratios[-1] / ratios[0]) < 0.02


def test_identity_with_se3_is_one(tmp_path):
    stamps, xyz, quat = long_helix()
    r, _, _ = go(tmp_path, xyz, "se3", "--segment-m", "5")
    assert r["n_segments"] == 7 and all(abs(s["ratio"] - 1) < 1e-9 for s in r["segments"])
    assert r["align_scale"] == 1.0


def test_jitter_is_smoothed_by_the_step(tmp_path):
    # white noise of 1 cm on every pose: at 200 Hz a raw path length would
    # grow a lot; on 0.5 s steps it stays near 1
    stamps, xyz, quat = long_helix()
    rng = np.random.default_rng(0)
    r, _, _ = go(tmp_path, xyz + rng.normal(0, 0.01, xyz.shape), "se3")
    assert all(abs(s["ratio"] - 1) < 0.03 for s in r["segments"])
    raw, _, _ = go(tmp_path, xyz + rng.normal(0, 0.01, xyz.shape), "se3", "--step-s", "0")
    assert min(s["ratio"] for s in raw["segments"]) > 1.2


@pytest.mark.parametrize("extra", [[], ["--align", "none2"], ["--align", "sim3", "--segment-m", "0"],
                                   ["--align", "sim3", "--step-s", "-1"]])
def test_usage_errors_exit_2(tmp_path, extra):
    stamps, xyz, quat = long_helix()
    ref = write_tum(tmp_path / "ref.tum", stamps, xyz, quat)
    p = tool("--est", ref, "--est-format", "tum", "--ref", ref, "--ref-format", "tum", *extra)
    assert p.returncode == 2


def test_path_shorter_than_one_piece_exits_3(tmp_path):
    stamps, xyz, quat = helix(n=400, rate_hz=200.0)  # 2 s, ~1.8 m
    ref = write_tum(tmp_path / "ref.tum", stamps, xyz, quat)
    p = tool("--est", ref, "--est-format", "tum", "--ref", ref, "--ref-format", "tum", "--align", "se3")
    assert p.returncode == 3 and "shorter than one" in p.stderr


def test_an_estimate_that_does_not_move_at_first_has_no_last_over_first(tmp_path):
    stamps, xyz, quat = long_helix()
    est = xyz.copy()
    est[:3000] = est[0]  # frozen for the first 15 s (~14 m of true path)
    r, _, _ = go(tmp_path, est, "se3")
    assert r["segments"][0]["ratio"] == 0 and r["ratio"]["last_over_first"] is None
