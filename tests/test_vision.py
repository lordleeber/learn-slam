"""Spec for vision/ (ROADMAP step-9: camera model, calibration, two-view geometry).

The C++ suite (vision/tests/, GoogleTest) holds the unit specification; this
file builds it with scripts/build_vision.sh, runs it, and checks the
acceptance numbers that the tools print:
- calibration of EuRoC cam0 from the checkerboard sequence: mean reprojection
  error < 0.5 px, on the fitted frames and on frames held out;
- two EuRoC frames: ORB -> essential matrix -> R, t -> triangulation -> PnP
  (R under 1 degree in every pair; t direction median under 5 degrees with
  at least 80% of the pairs under 5 degrees, as rewritten 2026-12-27),
  against the ground truth, under a rule fixed before running (MH_01, from
  frame 800 every 100 frames, pairs 10 frames apart, a third frame 10 later
  for PnP, pairs with a true baseline under 0.1 m reported apart);
- the pure-rotation and planar degenerate scenes, recording which model fails.

The data tests need datasets/euroc/calibration/cam_checkerboard
(scripts/fetch_euroc_calib.sh) and datasets/euroc/MH_01_easy
(scripts/fetch_euroc.sh); without them they are skipped.
"""
import json
import math
import shutil
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

from conftest import REPO, SCRIPTS, run

BUILD = REPO / "build" / "vision"
CALIB = REPO / "datasets" / "euroc" / "calibration" / "cam_checkerboard"
MH01 = REPO / "datasets" / "euroc" / "MH_01_easy"
have = Path("/usr/include/opencv4/opencv2/calib3d.hpp").exists() \
    and Path("/usr/include/gtest/gtest.h").exists() and Path("/usr/include/eigen3/Eigen/Core").exists() \
    and shutil.which("cmake") and shutil.which("ninja")
pytestmark = pytest.mark.skipif(not have, reason="needs libopencv-dev, libgtest-dev, libeigen3-dev, cmake, ninja-build")
need_calib = pytest.mark.skipif(not (CALIB / ".fetch_complete").exists(),
                                reason="needs scripts/fetch_euroc_calib.sh cam_checkerboard")
need_mh01 = pytest.mark.skipif(not (MH01 / "mav0" / "state_groundtruth_estimate0" / "data.csv").exists(),
                               reason="needs scripts/fetch_euroc.sh MH_01_easy")


@pytest.fixture(scope="module")
def built():
    p = run(["bash", SCRIPTS / "build_vision.sh"], timeout=900)
    assert p.returncode == 0, p.stdout + p.stderr
    return BUILD


def test_gtest_suite_passes(built, tmp_path):
    xml = tmp_path / "vision.xml"
    p = run([built / "vision_tests", f"--gtest_output=xml:{xml}"], timeout=600)
    assert xml.exists(), f"exit {p.returncode}\n{p.stdout[-3000:]}\n{p.stderr[-3000:]}"
    cases = list(ET.parse(xml).getroot().iter("testcase"))
    failed = [c.get("classname") + "." + c.get("name") for c in cases if c.find("failure") is not None]
    assert p.returncode == 0 and not failed, f"failed: {failed}\n{p.stdout[-3000:]}"
    assert len(cases) == 28  # the exact count: a test that disappears is noticed


@pytest.fixture(scope="module")
def calibration(built):
    p = run([built / "calib_run", "--seq", CALIB, "--euroc-yaml", MH01 / "mav0" / "cam0" / "sensor.yaml"],
            timeout=900)
    assert p.returncode == 0, p.stderr
    return json.loads(p.stdout)


@need_calib
@need_mh01
def test_acceptance_calibration_under_half_a_pixel(calibration):
    r = calibration
    assert r["frames_fit"] == 60 and r["frames_held_out"] == 60
    n = r["board"]["rows"] * r["board"]["cols"]
    assert (r["board"]["rows"], r["board"]["cols"]) == (7, 6)
    assert r["fit_px"]["n"] == 60 * n and r["held_out_px"]["n"] == 60 * n
    assert r["fit_px"]["mean"] < 0.5, r["fit_px"]
    assert r["held_out_px"]["mean"] < 0.5, r["held_out_px"]
    # the error computed with this repo's camera model is OpenCV's RMS
    assert abs(r["fit_px"]["rms"] - r["rms_opencv"]) < 1e-6
    # close to EuRoC's own calibration (recorded: fx differs by ~1.4%)
    c, e = r["calibrated"], r["euroc"]
    for k in ("fx", "fy"):
        assert abs(c[k] / e[k] - 1) < 0.03, (k, c[k], e[k])
    for k in ("cx", "cy"):
        assert abs(c[k] - e[k]) < 5, (k, c[k], e[k])


@pytest.fixture(scope="module")
def two_view(built):
    p = run([built / "two_view_run", "--seq", MH01], timeout=900)
    assert p.returncode == 0, p.stderr
    return json.loads(p.stdout)


@need_mh01
def test_two_view_rule_and_records(two_view):
    r = two_view
    assert r["rule"] == {"start": 800, "step": 100, "gap": 10, "min_baseline_m": 0.1}
    assert r["failed"] == 0 and r["pnp_failed"] == 0
    counted = [x for x in r["rows"] if x.get("counted")]
    assert len(counted) == r["counted"] >= 20
    assert r["counted"] + r["below_min_baseline"] == r["pairs"] == len(r["rows"])
    for x in counted:
        assert x["frame2"] == x["frame1"] + 10 and x["frame3"] == x["frame1"] + 20
        assert x["inliers"] >= 15 and x["points"] >= 6 and x["pnp_ok"]
        assert math.isfinite(x["dlt_vs_opencv"])
    # the hand-written DLT scales its rows, cv::triangulatePoints does not: the
    # same on exact data (vision_tests), apart by up to 17% of the depth for
    # the worst point of a pair on MH_01 (far, low parallax); typically ~1%
    worst = sorted(x["dlt_vs_opencv"] for x in counted)
    assert worst[len(worst) // 2] < 0.05, worst


@need_mh01
def test_acceptance_two_view_rotation_under_1deg(two_view):
    bad = [(x["frame1"], x["rotation_error_deg"]) for x in two_view["rows"]
           if x.get("counted") and not x["rotation_error_deg"] < 1.0]
    assert not bad, bad


@need_mh01
def test_acceptance_two_view_direction(two_view):
    # ROADMAP step-9 as rewritten 2026-12-27 (poyi chose 1): the median under
    # 5 degrees and at least 80% of the pairs under 5 degrees. The original
    # "every pair under 5 degrees" was 24/26; docs/baseline.md step-9 section 3
    # has why, and the distribution over a pair every 10 frames.
    d = sorted(x["direction_error_deg"] for x in two_view["rows"] if x.get("counted"))
    assert two_view["direction_error_deg"]["median"] < 5.0, two_view["direction_error_deg"]
    assert sum(v < 5.0 for v in d) >= 0.8 * len(d), d


@need_mh01
def test_pnp_on_the_third_frame(two_view):
    r = two_view
    assert r["pnp_rotation_error_deg"]["max"] < 2.0, r["pnp_rotation_error_deg"]
    # |t13| in units of |t12|: the triangulated scale carries over to frame 3
    assert abs(r["pnp_scale_ratio"]["median"] - 1) < 0.05, r["pnp_scale_ratio"]


@pytest.fixture(scope="module")
def degeneracy(built):
    p = run([built / "degeneracy_run"], timeout=600)
    assert p.returncode == 0, p.stderr
    return {s["scene"]: s for s in json.loads(p.stdout)["scenes"]}


def test_acceptance_degenerate_scenes_recorded(degeneracy):
    d = degeneracy
    assert set(d) == {"general", "pure_rotation", "planar"}
    for s in d.values():
        assert set(s["fails"]) == {"essential5", "eight_point", "homography"}
    # pure rotation: the homography is the model; it explains the points to the noise
    assert d["pure_rotation"]["fails"]["homography"] == 0
    assert d["pure_rotation"]["homography_rms_px"]["max"] < 1.5
    assert all(math.isnan(v) for k, v in d["pure_rotation"]["essential5_direction_deg"].items() if k != "n")
    # planar: the 8-point system loses rank and fails; the 5-point solver
    # mostly picks the wrong plane solution; the homography decomposition holds
    assert d["planar"]["fails"]["eight_point"] == 50
    assert d["planar"]["fails"]["essential5"] >= 40
    assert d["planar"]["fails"]["homography"] == 0
    assert d["planar"]["eight_sv7_over_sv1"]["median"] < 0.5 * d["general"]["eight_sv7_over_sv1"]["median"]
    # general: the homography cannot explain a 3D scene
    assert d["general"]["homography_rms_px"]["median"] > 3
    assert d["general"]["fails"]["eight_point"] <= 5


def test_tool_usage(built):
    for tool, bad in (("calib_run", []), ("calib_run", ["--seq"]), ("calib_run", ["--seq", "x", "--every", "0"]),
                      ("two_view_run", []), ("two_view_run", ["--seq", "x", "--gap", "y"]),
                      ("two_view_run", ["--seq", "x", "--min-baseline", "-1"]),
                      ("degeneracy_run", ["--points", "3"]), ("degeneracy_run", ["--what", "1"])):
        p = run([built / tool, *bad])
        assert p.returncode == 2, (tool, bad, p.stdout, p.stderr)


def test_tools_fail_on_missing_data(built, tmp_path):
    p = run([built / "two_view_run", "--seq", tmp_path])
    assert p.returncode == 1 and "two_view_run:" in p.stderr
    p = run([built / "calib_run", "--seq", tmp_path, "--euroc-yaml", tmp_path / "none.yaml"])
    assert p.returncode == 1 and "calib_run:" in p.stderr


def test_build_script_makes_its_own_build_directory(tmp_path):
    out = tmp_path / "no" / "such" / "vision"
    p = run(["bash", SCRIPTS / "build_vision.sh"], env={"VISION_BUILD": str(out)}, timeout=900)
    assert p.returncode == 0, p.stdout + p.stderr
    for b in ("vision_tests", "calib_run", "two_view_run", "degeneracy_run"):
        assert (out / b).exists()


def test_build_script_usage():
    p = run(["bash", SCRIPTS / "build_vision.sh", "--what"])
    assert p.returncode == 2


@need_calib
@need_mh01
def test_calib_run_fails_when_nothing_is_held_out(built):
    # self-review: an empty held-out set used to print a mean of 0 px
    p = run([built / "calib_run", "--seq", CALIB, "--euroc-yaml", MH01 / "mav0" / "cam0" / "sensor.yaml",
             "--every", "20", "--max-frames", "400"], timeout=600)
    assert p.returncode == 1 and "held out" in p.stderr, (p.returncode, p.stdout[-500:], p.stderr)


@need_calib
@need_mh01
def test_calib_run_takes_the_one_checkerboard_yaml(built, tmp_path):
    # self-review: the target used to be whichever .yaml the directory listed last
    seq = tmp_path / "seq"
    seq.mkdir()
    (seq / "mav0").symlink_to(CALIB / "mav0")
    board = next(CALIB.glob("*.yaml"))
    (seq / "z_board.yaml").write_text(board.read_text())
    (seq / "zz_other.yaml").write_text("target_type: 'aprilgrid'\ntagCols: 6\ntagRows: 6\n")
    args = [built / "calib_run", "--seq", seq, "--euroc-yaml", MH01 / "mav0" / "cam0" / "sensor.yaml",
            "--every", "50", "--max-frames", "10"]
    p = run(args, timeout=600)
    assert p.returncode == 0, p.stderr
    assert json.loads(p.stdout)["board"]["rows"] == 7
    (seq / "a_board_copy.yaml").write_text(board.read_text())
    p = run(args, timeout=600)
    assert p.returncode == 1 and "checkerboard" in p.stderr, (p.stdout[-300:], p.stderr)
