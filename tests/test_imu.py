"""Spec for imu/ (ROADMAP step-10: IMU integration and preintegration).

The C++ suite (imu/tests/, GoogleTest) holds the unit specification; this file
builds it with scripts/build_imu.sh, runs it, and checks the acceptance
numbers that the tools print on EuRoC MH_01:
- the IMU integrated alone from the ground truth: the position error against
  time is recorded (and grows), with the ground truth's bias and without;
- the preintegrated dR, dv, dp by hand against GTSAM's
  PreintegratedImuMeasurements (TangentPreintegration in this build) and
  ManifoldPreintegration: under 1e-6 (dR as an angle in radians);
- b_g changed by 0.01 rad/s: the first-order correction against integrating
  again, recorded for windows of 0.1 to 5 s.
The data tests need datasets/euroc/MH_01_easy (scripts/fetch_euroc.sh).
"""
import json
import math
import shutil
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

from conftest import REPO, SCRIPTS, run

BUILD = REPO / "build" / "imu"
MH01 = REPO / "datasets" / "euroc" / "MH_01_easy"
have = (REPO / "third_party" / "install" / "include" / "gtsam" / "navigation" / "ManifoldPreintegration.h").exists() \
    and Path("/usr/include/gtest/gtest.h").exists() and Path("/usr/include/eigen3/Eigen/Core").exists() \
    and shutil.which("cmake") and shutil.which("ninja")
pytestmark = pytest.mark.skipif(not have, reason="needs GTSAM (setup_third_party.sh gtsam), "
                                "libgtest-dev, libeigen3-dev, cmake, ninja-build")
need_mh01 = pytest.mark.skipif(not (MH01 / "mav0" / "imu0" / "data.csv").exists(),
                               reason="needs scripts/fetch_euroc.sh MH_01_easy")


@pytest.fixture(scope="module")
def built():
    p = run(["bash", SCRIPTS / "build_imu.sh"], timeout=900)
    assert p.returncode == 0, p.stdout + p.stderr
    return BUILD


def test_gtest_suite_passes(built, tmp_path):
    xml = tmp_path / "imu.xml"
    p = run([built / "imu_tests", f"--gtest_output=xml:{xml}"], timeout=600)
    assert xml.exists(), f"exit {p.returncode}\n{p.stdout[-3000:]}\n{p.stderr[-3000:]}"
    cases = list(ET.parse(xml).getroot().iter("testcase"))
    failed = [c.get("classname") + "." + c.get("name") for c in cases if c.find("failure") is not None]
    assert p.returncode == 0 and not failed, f"failed: {failed}\n{p.stdout[-3000:]}"
    assert len(cases) == 15  # the exact count: a test that disappears is noticed


@pytest.fixture(scope="module")
def integration(built):
    p = run([built / "imu_integrate_run", "--seq", MH01], timeout=600)
    assert p.returncode == 0, p.stderr
    return json.loads(p.stdout)


@need_mh01
def test_acceptance_pure_integration_error_against_time(integration):
    r = integration
    assert r["duration_s"] == 60 and [x["start_s"] for x in r["runs"]] == [0, 20, 40, 60, 80]
    marks = ["0.5", "1", "2", "5", "10", "20", "30", "60"]
    for x in r["runs"]:
        for m in ("gt_start", "gt_track", "zero"):
            e = x[m]["position_error_m"]
            assert list(e) == marks, (x["start_s"], m)
            assert all(math.isfinite(v) and v >= 0 for v in e.values())
            # it drifts: a minute is far worse than a second
            assert e["60"] > 10 * e["1"], (x["start_s"], m, e)
        # without the bias it is worse, from the first second
        assert x["zero"]["position_error_m"]["1"] > x["gt_start"]["position_error_m"]["1"]
        assert x["zero"]["position_error_m"]["10"] > 10 * x["gt_start"]["position_error_m"]["10"]
    # the curve for the figure, every 0.5 s of the first run
    c = r["runs"][0]["gt_start"]["curve"]
    assert len(c) == 120 and abs(c[0][0] - 0.5) < 0.006 and abs(c[-1][0] - 60) < 0.006
    assert all(b[0] - a[0] > 0.49 for a, b in zip(c, c[1:]))


@pytest.fixture(scope="module")
def preint(built):
    p = run([built / "preint_run", "--seq", MH01], timeout=600)
    assert p.returncode == 0, p.stderr
    return json.loads(p.stdout)


@need_mh01
def test_acceptance_preintegration_matches_gtsam(preint):
    ws = preint["windows"]
    assert [w["window_s"] for w in ws] == [0.1, 0.5, 1, 2, 5]
    for w in ws:
        assert w["count"] >= 15, w
        for k in ("tangent_vs_gtsam_preintegrated_imu_measurements", "manifold_vs_gtsam_manifold_preintegration"):
            g = w[k]
            assert math.radians(g["R_deg"]) < 1e-6 and g["v_mps"] < 1e-6 and g["p_m"] < 1e-6, (w["window_s"], k, g)
        # the correction itself agrees with GTSAM's biasCorrectedDelta
        for s in ("tangent", "manifold"):
            g = w["correction_vs_gtsam"][s]
            assert math.radians(g["R_deg"]) < 1e-9 and g["v_mps"] < 1e-9 and g["p_m"] < 1e-9, (w["window_s"], s, g)


@need_mh01
def test_acceptance_bias_change_first_order_recorded(preint):
    assert preint["dbg_radps"] == 0.01
    for w in preint["windows"]:
        for s in ("tangent", "manifold"):
            fo = w["first_order_vs_reintegration"][s]
            assert set(fo) == {"x", "y", "z", "xyz"}
            for d, g in fo.items():
                for v in g.values():
                    assert math.isfinite(v) and v >= 0, (w["window_s"], s, d, g)
                # the gap is second order: far below the change itself
                # (0.01 rad/s over the window, as an angle)
                assert g["R_deg"] < 0.05 * math.degrees(0.01 * w["window_s"]), (w["window_s"], s, d, g)
    # and it grows with the window
    gaps = [w["first_order_vs_reintegration"]["tangent"]["xyz"]["p_m"] for w in preint["windows"]]
    assert gaps == sorted(gaps), gaps


def test_tool_usage(built):
    for tool, bad in (("imu_integrate_run", []), ("imu_integrate_run", ["--seq"]),
                      ("imu_integrate_run", ["--seq", "x", "--duration", "0"]),
                      ("imu_integrate_run", ["--seq", "x", "--starts", "a"]),
                      ("preint_run", []), ("preint_run", ["--seq", "x", "--every", "-1"]),
                      ("preint_run", ["--seq", "x", "--windows", ""]), ("preint_run", ["--what", "1"])):
        p = run([built / tool, *bad])
        assert p.returncode == 2, (tool, bad, p.stdout, p.stderr)


def test_tools_fail_on_missing_data(built, tmp_path):
    for tool in ("imu_integrate_run", "preint_run"):
        p = run([built / tool, "--seq", tmp_path])
        assert p.returncode == 1 and f"{tool}:" in p.stderr, (tool, p.stderr)


def test_build_script_makes_its_own_build_directory(tmp_path):
    out = tmp_path / "no" / "such" / "imu"
    p = run(["bash", SCRIPTS / "build_imu.sh"], env={"IMU_BUILD": str(out)}, timeout=900)
    assert p.returncode == 0, p.stdout + p.stderr
    for b in ("imu_tests", "imu_integrate_run", "preint_run"):
        assert (out / b).exists()


def test_build_script_usage():
    p = run(["bash", SCRIPTS / "build_imu.sh", "--what"])
    assert p.returncode == 2


def fake_sequence(root, imu_end_s=10.5, gap=None, gt_start_s=0.0025, gt_end_s=9.0025, acc_z=9.81):
    """A standing-still EuRoC-like sequence: IMU every 5 ms from 0 (minus a
    gap (a, b) in seconds), ground truth every 5 ms on a grid offset by 2.5 ms."""
    t0 = 1_403_636_579_758_555_392
    imu = root / "mav0" / "imu0"
    gt = root / "mav0" / "state_groundtruth_estimate0"
    imu.mkdir(parents=True)
    gt.mkdir(parents=True)
    rows = ["#t,wx,wy,wz,ax,ay,az"]
    for k in range(int(round(imu_end_s / 0.005)) + 1):
        s = k * 0.005
        if gap and gap[0] < s < gap[1]:
            continue
        rows.append(f"{t0 + k * 5_000_000},0,0,0,0,0,{acc_z}")
    (imu / "data.csv").write_text("\n".join(rows) + "\n")
    rows = ["#t,p,q,v,bw,ba"]
    k = 0
    while gt_start_s + k * 0.005 <= gt_end_s + 1e-9:
        rows.append(f"{t0 + int(round((gt_start_s + k * 0.005) * 1e9))},0,0,0,1,0,0,0,0,0,0,0,0,0,0,0,0")
        k += 1
    (gt / "data.csv").write_text("\n".join(rows) + "\n")
    return root


def test_integrate_run_to_the_last_ground_truth_row(built, tmp_path):
    # self-review: a window that ends on the last ground-truth row used to
    # take one IMU sample past it and fail
    seq = fake_sequence(tmp_path / "seq")
    p = run([built / "imu_integrate_run", "--seq", seq, "--starts", "6", "--duration", "3"])
    assert p.returncode == 0, p.stderr
    r = json.loads(p.stdout)["runs"][0]["gt_start"]
    assert r["end_position_error_m"] < 1e-9 and list(r["position_error_m"]) == ["0.5", "1", "2"]


def test_integrate_run_fails_when_the_imu_ends_early(built, tmp_path):
    seq = fake_sequence(tmp_path / "seq", imu_end_s=8.0)
    p = run([built / "imu_integrate_run", "--seq", seq, "--starts", "6", "--duration", "3"])
    assert p.returncode == 1 and "IMU" in p.stderr, (p.returncode, p.stderr)


def test_integrate_run_curve_across_an_imu_gap(built, tmp_path):
    # self-review: one curve point per sample used to shift the labels after a gap
    # 0.1 m/s^2 of unmodelled acceleration: the error at time t is 0.05 t^2
    # (the last sample is held across the gap). A point is the first sample at
    # or after each 0.5 s mark, at that sample's own time: one point for the
    # marks that fall in the gap
    seq = fake_sequence(tmp_path / "seq", gap=(0.9, 2.1), acc_z=9.91)
    p = run([built / "imu_integrate_run", "--seq", seq, "--starts", "0", "--duration", "3"])
    assert p.returncode == 0, p.stderr
    c = json.loads(p.stdout)["runs"][0]["gt_start"]["curve"]
    assert [round(x[0], 2) for x in c] == [0.5, 2.1, 2.5, 3.0], c
    for t, e in c:
        assert abs(e - 0.05 * t * t) < 1e-6, (t, e)


def test_preint_run_refuses_a_step_below_a_nanosecond(built):
    # self-review: --every 1e-10 rounded to a 0 ns step and never ended
    p = run([built / "preint_run", "--seq", "x", "--every", "1e-10"], timeout=20)
    assert p.returncode == 2, (p.stdout, p.stderr)
