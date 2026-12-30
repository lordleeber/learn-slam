"""The OpenVINS node's health check (ROADMAP step-21), as a C++ test
program: ros2/learn_slam_orbslam3/test/feature_health_test.cpp checks
learn_slam::FeatureHealth (include/learn_slam_orbslam3/feature_health.hpp):
fewer than min_features tracked features for low_s seconds makes OpenVINS's
pose unhealthy, as many seconds with enough make it healthy again.
scripts/build_ros2_pkgs.sh builds the program (also --fake-only)."""
import subprocess

import pytest

from conftest import REPO, SCRIPTS, run


@pytest.fixture(scope="module")
def build(tmp_path_factory):
    b = tmp_path_factory.mktemp("build")
    r = run(["bash", SCRIPTS / "build_ros2_pkgs.sh", "--fake-only", "--build-dir", b], timeout=900)
    assert r.returncode == 0, r.stdout[-3000:] + r.stderr[-3000:]
    return b


def test_feature_health(build):
    exe = build / "feature_health_test"
    assert exe.exists(), "build_ros2_pkgs.sh did not build feature_health_test"
    r = subprocess.run([exe], capture_output=True, text=True, timeout=60)
    assert r.returncode == 0, r.stdout + r.stderr
    assert "all checks passed" in r.stdout
