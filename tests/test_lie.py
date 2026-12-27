"""Spec for lie/ (ROADMAP step-6: SO(3)/SE(3) by hand, tested against Sophus).

The C++ suite (lie/tests/test_lie.cpp, GoogleTest) holds the specification;
this file builds it with scripts/build_lie.sh, runs it, and checks the
acceptance numbers that lie_check prints:
- 10,000 rotation vectors (general, near 0, near pi): |Log(Exp(phi)) - phi|
  < 1e-9 and the same as Sophus (< 1e-9);
- the right Jacobian against numeric differentiation: relative error < 1e-6.
"""
import json
import shutil
import xml.etree.ElementTree as ET

import pytest

from conftest import REPO, SCRIPTS, run

BUILD = REPO / "build" / "lie"
have = (REPO / "third_party" / "install" / "include" / "sophus" / "so3.hpp").exists() \
    and shutil.which("cmake") and shutil.which("ninja")
pytestmark = pytest.mark.skipif(not have, reason="needs Sophus (setup_third_party.sh sophus), cmake, ninja")


@pytest.fixture(scope="module")
def built():
    p = run(["bash", SCRIPTS / "build_lie.sh"], timeout=600)
    assert p.returncode == 0, p.stdout + p.stderr
    return BUILD


def test_gtest_suite_passes(built, tmp_path):
    xml = tmp_path / "lie.xml"
    p = run([built / "lie_tests", f"--gtest_output=xml:{xml}"], timeout=600)
    cases = ET.parse(xml).getroot().iter("testcase")
    failed = [c.get("classname") + "." + c.get("name") for c in cases if c.find("failure") is not None]
    assert p.returncode == 0 and not failed, f"failed: {failed}\n{p.stdout[-3000:]}"


def test_acceptance_numbers(built):
    p = run([built / "lie_check"], timeout=600)
    assert p.returncode == 0, p.stderr
    r = json.loads(p.stdout)
    assert r["all"]["n"] == 10000
    assert {g: r[g]["n"] for g in ("general", "near_0", "near_pi")} == {"general": 7000, "near_0": 1500, "near_pi": 1500}
    for g in ("general", "near_0", "near_pi"):
        assert r[g]["log_exp"] < 1e-9, (g, r[g])
        assert r[g]["log_vs_sophus"] < 1e-9, (g, r[g])
        assert r[g]["exp_vs_sophus"] < 1e-12, (g, r[g])
        assert r[g]["jr_rel"] < 1e-6, (g, r[g])
        assert r[g]["jl_rel"] < 1e-6, (g, r[g])
        assert r[g]["se3_jr_rel"] < 1e-6, (g, r[g])


def test_build_script_usage():
    p = run(["bash", SCRIPTS / "build_lie.sh", "--what"])
    assert p.returncode == 2
