"""Spec for graph/ (ROADMAP step-8: GTSAM pose graph and marginalisation).

The C++ suite (graph/tests/, GoogleTest) holds the unit specification; this
file builds it with scripts/build_graph.sh, runs it, and checks the
acceptance numbers that the tools print:
- one lap of 2D odometry with and without a loop edge: the end-pose error and
  the Marginals covariance of the end pose, both recorded (and the loop edge
  shrinks both);
- a 3-variable Schur complement worked by hand agrees with the program to 1e-9.
"""
import json
import math
import shutil
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

from conftest import REPO, SCRIPTS, run

BUILD = REPO / "build" / "graph"
have = (REPO / "third_party" / "install" / "include" / "gtsam" / "nonlinear" / "Marginals.h").exists() \
    and Path("/usr/include/gtest/gtest.h").exists() and Path("/usr/include/eigen3/Eigen/Core").exists() \
    and shutil.which("cmake") and shutil.which("ninja")
pytestmark = pytest.mark.skipif(not have, reason="needs GTSAM (setup_third_party.sh gtsam), "
                                "libgtest-dev, libeigen3-dev, cmake, ninja-build")


@pytest.fixture(scope="module")
def built():
    p = run(["bash", SCRIPTS / "build_graph.sh"], timeout=900)
    assert p.returncode == 0, p.stdout + p.stderr
    return BUILD


def test_gtest_suite_passes(built, tmp_path):
    xml = tmp_path / "graph.xml"
    p = run([built / "graph_tests", f"--gtest_output=xml:{xml}"], timeout=600)
    # a crash writes no XML: show its output, not a parse error (self-review)
    assert xml.exists(), f"exit {p.returncode}\n{p.stdout[-3000:]}\n{p.stderr[-3000:]}"
    cases = list(ET.parse(xml).getroot().iter("testcase"))
    failed = [c.get("classname") + "." + c.get("name") for c in cases if c.find("failure") is not None]
    assert p.returncode == 0 and not failed, f"failed: {failed}\n{p.stdout[-3000:]}"
    assert len(cases) == 15  # the exact count: a test that disappears is noticed (self-review)


@pytest.fixture(scope="module")
def pose_graph(built):
    p = run([built / "pose_graph_run", "--monte-carlo", "200"], timeout=600)
    assert p.returncode == 0, p.stderr
    return json.loads(p.stdout)


def test_acceptance_loop_edge_changes_recorded(pose_graph):
    r = pose_graph
    n = r["config"]["steps"]
    assert len(r["truth"]) == n + 1 and len(r["dead_reckoning"]) == n + 1
    o, c = r["without_loop"], r["with_loop"]
    for s in (o, c):
        assert len(s["estimate"]) == n + 1
        for k in ("end_position_error_m", "end_heading_error_deg", "end_cov_det", "end_nees"):
            assert math.isfinite(s[k]), k
        assert len(s["end_sigma"]) == 3 and all(v > 0 for v in s["end_sigma"])
        assert len(s["mid_cov"]) == 3 and len(s["mid_sigma"]) == 3
        cov = s["end_cov"]
        assert all(abs(cov[i][j] - cov[j][i]) <= 1e-12 * abs(cov[i][i]) for i in range(3) for j in range(3))
        assert s["isam2_vs_batch"] < 1e-6
    # the loop edge: both the error and the uncertainty of the end pose shrink
    assert c["end_position_error_m"] < o["end_position_error_m"]
    assert all(a < b for a, b in zip(c["end_sigma"], o["end_sigma"]))
    assert c["end_cov_det"] < o["end_cov_det"]
    # and so does the pose across the circle from the loop (x_{N/2})
    assert all(a < b for a, b in zip(c["mid_sigma"], o["mid_sigma"]))
    # without the loop the optimum is dead reckoning: nothing to correct
    assert o["final_error"] < 1e-9 and c["final_error"] < c["initial_error"]


def test_covariance_matches_monte_carlo(pose_graph):
    mc = pose_graph["monte_carlo"]
    assert mc["runs"] == 200
    for k in ("without_loop", "with_loop"):
        # NEES of a right 3-dof covariance has mean 3; 200 runs: sd 0.17
        assert abs(mc[k]["mean_nees"] - 3.0) < 0.6, (k, mc[k])
    assert mc["with_loop"]["mean_end_position_error_m"] < mc["without_loop"]["mean_end_position_error_m"] / 5


def test_acceptance_schur_by_hand(built):
    p = run([built / "schur_check"], timeout=600)
    assert p.returncode == 0, p.stderr
    r = json.loads(p.stdout)
    assert r["information_matrix"] == [[6, -1, -4], [-1, 2, -1], [-4, -1, 5]]
    assert [s["keep"] for s in r["single"]] == ["x1", "x2", "x3"]
    assert r["max_abs_schur_minus_hand"] < 1e-9, r
    assert r["max_abs_schur_minus_gtsam"] < 1e-9, r


def test_pose_graph_run_usage(built):
    for bad in (["--seed"], ["--steps", "x"], ["--steps", "2"], ["--what", "1"]):
        p = run([built / "pose_graph_run", *bad])
        assert p.returncode == 2, (bad, p.stdout, p.stderr)


def test_build_script_makes_its_own_build_directory(tmp_path):
    out = tmp_path / "no" / "such" / "graph"
    p = run(["bash", SCRIPTS / "build_graph.sh"], env={"GRAPH_BUILD": str(out)}, timeout=900)
    assert p.returncode == 0, p.stdout + p.stderr
    for b in ("graph_tests", "pose_graph_run", "schur_check"):
        assert (out / b).exists()


def test_build_script_usage():
    p = run(["bash", SCRIPTS / "build_graph.sh", "--what"])
    assert p.returncode == 2
