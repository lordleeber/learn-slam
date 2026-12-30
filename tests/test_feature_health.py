"""The OpenVINS node's health check (ROADMAP step-21), as a C++ test
program: ros2/learn_slam_orbslam3/test/feature_health_test.cpp checks
learn_slam::FeatureHealth (include/learn_slam_orbslam3/feature_health.hpp,
header only): fewer than min_features tracked features for low_s seconds
while the IMU is at rest makes OpenVINS's pose unhealthy, as many seconds
with enough make it healthy again. Compiled here with the system's c++
(review: no ROS 2 needed, so the test runs on any machine)."""
import shutil
import subprocess

import pytest

from conftest import REPO

PKG = REPO / "ros2" / "learn_slam_orbslam3"


@pytest.mark.skipif(shutil.which("c++") is None, reason="no C++ compiler")
def test_feature_health(tmp_path):
    exe = tmp_path / "feature_health_test"
    r = subprocess.run(["c++", "-std=c++17", "-Wall", "-Wextra", "-Werror", "-I", PKG / "include",
                        PKG / "test" / "feature_health_test.cpp", "-o", exe],
                       capture_output=True, text=True, timeout=120)
    assert r.returncode == 0, r.stdout + r.stderr
    r = subprocess.run([exe], capture_output=True, text=True, timeout=60)
    assert r.returncode == 0, r.stdout + r.stderr
    assert "all checks passed" in r.stdout
