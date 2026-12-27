"""Spec for lie/ (ROADMAP step-6: SO(3)/SE(3) by hand, tested against Sophus).

The C++ suite (lie/tests/test_lie.cpp, GoogleTest) holds the specification;
this file builds it with scripts/build_lie.sh, runs it, and checks the
acceptance numbers that lie_check prints:
- 10,000 rotation vectors (general, near 0, near pi): |Log(Exp(phi)) - phi|
  < 1e-9 and the same as Sophus (< 1e-9);
- the right Jacobian against numeric differentiation: relative error < 1e-6.
"""
import json
import math
import shutil
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

from conftest import REPO, SCRIPTS, run

BUILD = REPO / "build" / "lie"
have = (REPO / "third_party" / "install" / "include" / "sophus" / "so3.hpp").exists() \
    and Path("/usr/include/gtest/gtest.h").exists() and Path("/usr/include/eigen3/Eigen/Core").exists() \
    and shutil.which("cmake") and shutil.which("ninja")
pytestmark = pytest.mark.skipif(not have, reason="needs Sophus (setup_third_party.sh sophus), "
                                "libgtest-dev, libeigen3-dev, cmake, ninja-build")


@pytest.fixture(scope="module")
def built():
    p = run(["bash", SCRIPTS / "build_lie.sh"], timeout=600)
    assert p.returncode == 0, p.stdout + p.stderr
    return BUILD


def test_gtest_suite_passes(built, tmp_path):
    xml = tmp_path / "lie.xml"
    p = run([built / "lie_tests", f"--gtest_output=xml:{xml}"], timeout=600)
    # a crash writes no XML: show its output, not a parse error (step-8 self-review)
    assert xml.exists(), f"exit {p.returncode}\n{p.stdout[-3000:]}\n{p.stderr[-3000:]}"
    cases = ET.parse(xml).getroot().iter("testcase")
    failed = [c.get("classname") + "." + c.get("name") for c in cases if c.find("failure") is not None]
    assert p.returncode == 0 and not failed, f"failed: {failed}\n{p.stdout[-3000:]}"


def test_acceptance_numbers(built):
    p = run([built / "lie_check"], timeout=600)
    assert p.returncode == 0, p.stderr
    r = json.loads(p.stdout)
    assert r["all"]["n"] == 10000
    assert {g: r[g]["n"] for g in ("general", "near_0", "near_pi")} == {"general": 7000, "near_0": 1500, "near_pi": 1500}
    # a NaN would compare false with every bound: lie_check counts them (self-review)
    assert r["all"]["nonfinite"] == 0, r["all"]
    limits = {"log_exp": 1e-9, "log_vs_sophus": 1e-9, "exp_vs_sophus": 1e-12, "jr_rel": 1e-6, "jl_rel": 1e-6,
              # SE(3): translations up to 17 m, so absolute bounds scale with it
              "se3_log_exp": 1e-12, "se3_exp_vs_series": 1e-12, "se3_log_vs_sophus": 1e-12,
              "se3_exp_vs_sophus": 1e-6, "se3_jr_rel": 1e-6, "se3_jl_rel": 1e-6}
    for g in ("general", "near_0", "near_pi"):
        for k, lim in limits.items():
            assert math.isfinite(r[g][k]) and r[g][k] < lim, (g, k, r[g][k])


def test_build_script_makes_its_own_build_directory(tmp_path):
    # self-review: on a fresh clone build/ does not exist yet
    out = tmp_path / "no" / "such" / "lie"
    p = run(["bash", SCRIPTS / "build_lie.sh"], env={"LIE_BUILD": str(out)}, timeout=600)
    assert p.returncode == 0, p.stdout + p.stderr
    assert (out / "lie_tests").exists() and (out / "lie_check").exists()


def test_build_script_usage():
    p = run(["bash", SCRIPTS / "build_lie.sh", "--what"])
    assert p.returncode == 2
