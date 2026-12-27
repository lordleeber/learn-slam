"""Spec for optim/ (ROADMAP step-7: Gauss-Newton / LM by hand, BAL with Ceres).

The C++ suites (optim/tests/, GoogleTest) hold the unit specification; this
file builds them with scripts/build_optim.sh, runs them, and checks the
acceptance numbers that the tools print:
- the hand-written GN on y = exp(a x^2 + b x + c) (slambook ch. 6 data):
  every parameter within 0.05, and a cost curve;
- BAL (problem-16-22106 from the Ceres source) solved with Ceres: the mean
  reprojection error drops by more than ten times, with DENSE_SCHUR and
  SPARSE_SCHUR both timed.
"""
import json
import shutil
from pathlib import Path

import pytest

from conftest import REPO, SCRIPTS, run

BUILD = REPO / "build" / "optim"
BAL = REPO / "third_party" / "src" / "ceres" / "data" / "problem-16-22106-pre.txt"
have = (REPO / "third_party" / "install" / "include" / "ceres" / "ceres.h").exists() \
    and (REPO / "third_party" / "src" / "ceres" / "examples" / "snavely_reprojection_error.h").exists() \
    and Path("/usr/include/gtest/gtest.h").exists() and Path("/usr/include/eigen3/Eigen/Core").exists() \
    and shutil.which("cmake") and shutil.which("ninja")
pytestmark = pytest.mark.skipif(not have, reason="needs Ceres (setup_third_party.sh ceres), "
                                "libgtest-dev, libeigen3-dev, cmake, ninja-build")


@pytest.fixture(scope="module")
def built():
    p = run(["bash", SCRIPTS / "build_optim.sh"], timeout=900)
    assert p.returncode == 0, p.stdout + p.stderr
    return BUILD


def test_gtest_suite_passes(built, tmp_path):
    import xml.etree.ElementTree as ET
    xml = tmp_path / "optim.xml"
    p = run([built / "optim_tests", f"--gtest_output=xml:{xml}"], timeout=600)
    cases = list(ET.parse(xml).getroot().iter("testcase"))
    failed = [c.get("classname") + "." + c.get("name") for c in cases if c.find("failure") is not None]
    assert p.returncode == 0 and not failed, f"failed: {failed}\n{p.stdout[-3000:]}"
    assert len(cases) >= 20


def curve_fit(built, *args):
    p = run([built / "curve_fit_run", *args], timeout=600)
    assert p.returncode == 0, p.stderr
    return json.loads(p.stdout)


def test_curve_fit_runs_slambooks_problem(built):
    r = curve_fit(built)
    assert r["data"]["n"] == 100 and r["data"]["sigma"] == 1.0
    assert r["truth"] == [1.0, 2.0, 1.0] and r["start"] == [2.0, -1.0, 5.0]


def test_gn_cost_curve(built):
    r = curve_fit(built)
    for solver in ("gn", "lm"):
        h = r[solver]["history"]
        assert r[solver]["converged"], r[solver]["stop"]
        assert len(h) >= 2 and h[0]["iteration"] == 0
        assert h[-1]["cost"] < h[0]["cost"] / 1000
    # every GN step on this problem lowers the cost, up to rounding at the
    # minimum (it is not guaranteed in general: that is what LM's damping adds)
    costs = [it["cost"] for it in r["gn"]["history"]]
    assert all(b <= a * (1 + 1e-12) for a, b in zip(costs, costs[1:])), costs


def test_gn_reaches_the_least_squares_optimum(built):
    r = curve_fit(built)
    assert r["gn_minus_ceres"] < 1e-6, r["gn_minus_ceres"]
    assert r["ceres"]["termination"] == "CONVERGENCE"


def test_acceptance_gn_parameter_error(built):
    # ROADMAP: "手刻 GN 每個參數收斂誤差 < 0.05" (placeholder: the reading is
    # poyi's choice, see the PR)
    r = curve_fit(built)
    assert r["gn"]["max_abs_error"] < 0.05, r["gn"]["abs_error"]


def test_curve_fit_usage(built):
    for bad in (["--n"], ["--n", "x"], ["--start", "1,2"], ["--sigma", "-1"], ["--what", "1"]):
        p = run([built / "curve_fit_run", *bad])
        assert p.returncode == 2, (bad, p.stdout, p.stderr)


@pytest.fixture(scope="module")
def bal_result(built, tmp_path_factory):
    out = tmp_path_factory.mktemp("bal")
    p = run(["bash", SCRIPTS / "run_bal.sh", out], env={"BAL_REPEAT": "3"}, timeout=1800)
    assert p.returncode == 0, p.stdout + p.stderr
    return json.loads((out / "result.json").read_text()), p.stdout


def test_acceptance_bal_reprojection_drops_tenfold(bal_result):
    r, _ = bal_result
    assert (r["num_cameras"], r["num_points"], r["num_observations"]) == (16, 22106, 83718)
    assert set(r["solvers"]) == {"DENSE_SCHUR", "SPARSE_SCHUR"}
    for name, s in r["solvers"].items():
        assert len(s["runs"]) == 3
        for run_ in s["runs"]:
            b, a = run_["before"], run_["after"]
            assert b["nonfinite"] == 0 and a["nonfinite"] == 0
            assert run_["termination"] == "CONVERGENCE", (name, run_["termination"])
            assert a["mean"] * 10 < b["mean"], (name, b["mean"], a["mean"])


def test_acceptance_bal_both_solvers_timed_and_agree(bal_result):
    r, stdout = bal_result
    s = r["solvers"]
    for name in ("DENSE_SCHUR", "SPARSE_SCHUR"):
        assert s[name]["median_total_s"] > 0 and s[name]["min_total_s"] <= s[name]["median_total_s"]
        assert s[name]["median_linear_solver_s"] > 0
        assert name in stdout
    # the same problem, the same minimum: only the linear algebra differs
    d, sp = s["DENSE_SCHUR"]["runs"][0]["after"], s["SPARSE_SCHUR"]["runs"][0]["after"]
    assert abs(d["cost"] - sp["cost"]) <= 1e-6 * d["cost"]


def test_run_bal_checks_the_sha256(built, tmp_path):
    bad = tmp_path / BAL.name
    data = bytearray(BAL.read_bytes())
    data[-2] = ord("9") if data[-2] != ord("9") else ord("8")
    bad.write_bytes(bytes(data))
    out = tmp_path / "out"
    p = run(["bash", SCRIPTS / "run_bal.sh", out], env={"BAL_FILE": str(bad), "BAL_REPEAT": "1"}, timeout=600)
    assert p.returncode == 1 and "SHA-256 mismatch" in p.stderr, p.stdout + p.stderr
    assert not (out / "result.json").exists()


def test_run_bal_needs_a_known_file(built, tmp_path):
    other = tmp_path / "problem-1-1-pre.txt"
    other.write_text("1 1 1\n0 0 0 0\n" + "0\n" * 12)
    p = run(["bash", SCRIPTS / "run_bal.sh", tmp_path / "out"], env={"BAL_FILE": str(other)})
    assert p.returncode == 1 and "no SHA-256" in p.stderr, p.stderr


def test_run_bal_usage():
    for args in (["a", "b"], ["--help"]):
        p = run(["bash", SCRIPTS / "run_bal.sh", *args])
        assert p.returncode == 2, (args, p.stderr)


def test_bal_solve_rejects_an_unknown_solver(built):
    p = run([built / "bal_solve", "--input", BAL, "--solver", "NO_SUCH"], timeout=600)
    assert p.returncode == 2 and "unknown linear solver" in p.stderr, p.stderr


def test_build_script_makes_its_own_build_directory(tmp_path):
    out = tmp_path / "no" / "such" / "optim"
    p = run(["bash", SCRIPTS / "build_optim.sh"], env={"OPTIM_BUILD": str(out)}, timeout=900)
    assert p.returncode == 0, p.stdout + p.stderr
    for b in ("optim_tests", "curve_fit_run", "bal_solve"):
        assert (out / b).exists()


def test_build_script_usage():
    p = run(["bash", SCRIPTS / "build_optim.sh", "--what"])
    assert p.returncode == 2
