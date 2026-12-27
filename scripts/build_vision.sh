#!/usr/bin/env bash
# build_vision.sh — build vision/ (step-9: camera model, calibration, two-view
# geometry) into build/vision: the library, vision_tests
# (GoogleTest, against OpenCV), calib_run, two_view_run and degeneracy_run.
#
# Needs: Eigen 3.4, GoogleTest and ninja from apt (libeigen3-dev,
# libgtest-dev, ninja-build) and OpenCV 4 from apt (libopencv-dev, in
# scripts/third_party.lock for ORB-SLAM3). Stops with the command to run when one is missing.
# Usage: scripts/build_vision.sh [--clean]
# Env: VISION_BUILD (default build/vision) — where to build
set -euo pipefail
REPO=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
BUILD=${VISION_BUILD:-$REPO/build/vision}
die() { echo "ERROR: $*" >&2; exit 1; }
case ${1:-} in
    "") ;;
    --clean) rm -rf -- "${BUILD:?}" ;;
    *) echo "usage: scripts/build_vision.sh [--clean]" >&2; exit 2 ;;
esac
[[ -f /usr/include/eigen3/Eigen/Core ]] || die "Eigen 3 not found; sudo apt-get install libeigen3-dev"
[[ -f /usr/include/gtest/gtest.h ]] || die "GoogleTest not found; sudo apt-get install libgtest-dev"
[[ -f /usr/include/opencv4/opencv2/calib3d.hpp ]] || die "OpenCV 4 not found; sudo apt-get install libopencv-dev"
command -v ninja >/dev/null 2>&1 || die "ninja not found; sudo apt-get install ninja-build"
mkdir -p "$BUILD"
cmake -S "$REPO/vision" -B "$BUILD" -G Ninja \
    > "$BUILD/configure.log" 2>&1 || { cat "$BUILD/configure.log" >&2; die "cmake configure failed"; }
cmake --build "$BUILD" 2>&1 | tail -20
for b in vision_tests calib_run two_view_run degeneracy_run; do [[ -x $BUILD/$b ]] || die "$b was not built"; done
echo "built: $BUILD/vision_tests $BUILD/calib_run $BUILD/two_view_run $BUILD/degeneracy_run"
