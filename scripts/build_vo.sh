#!/usr/bin/env bash
# build_vo.sh — build vo/ (step-11 stereo VO, step-12 mono VO, step-13 local
# BA) into build/vo: the library, vo_tests (GoogleTest, rendered synthetic
# scenes), vo_run (stereo) and mono_run (one EuRoC sequence -> TUM
# trajectory and a JSON summary).
#
# Needs: Eigen 3.4, GoogleTest and ninja from apt (libeigen3-dev,
# libgtest-dev, ninja-build), OpenCV 4 from apt (libopencv-dev, in
# scripts/third_party.lock for ORB-SLAM3) and Ceres 2.2 in third_party/install
# (scripts/setup_third_party.sh ceres, as for step-7). Stops with the command
# to run when one is missing.
# Usage: scripts/build_vo.sh [--clean]
# Env: VO_BUILD (default build/vo) — where to build
set -euo pipefail
REPO=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
BUILD=${VO_BUILD:-$REPO/build/vo}
PREFIX=$REPO/third_party/install  # Ceres (step-13)
die() { echo "ERROR: $*" >&2; exit 1; }
case ${1:-} in
    "") ;;
    --clean) rm -rf -- "${BUILD:?}" ;;
    *) echo "usage: scripts/build_vo.sh [--clean]" >&2; exit 2 ;;
esac
[[ -f /usr/include/eigen3/Eigen/Core ]] || die "Eigen 3 not found; sudo apt-get install libeigen3-dev"
[[ -f /usr/include/gtest/gtest.h ]] || die "GoogleTest not found; sudo apt-get install libgtest-dev"
[[ -f /usr/include/opencv4/opencv2/calib3d.hpp ]] || die "OpenCV 4 not found; sudo apt-get install libopencv-dev"
[[ -f $PREFIX/include/ceres/ceres.h ]] || die "Ceres not found in $PREFIX; run scripts/setup_third_party.sh ceres"
command -v ninja >/dev/null 2>&1 || die "ninja not found; sudo apt-get install ninja-build"
mkdir -p "$BUILD"
cmake -S "$REPO/vo" -B "$BUILD" -G Ninja -DCMAKE_PREFIX_PATH="$PREFIX" \
    > "$BUILD/configure.log" 2>&1 || { cat "$BUILD/configure.log" >&2; die "cmake configure failed"; }
cmake --build "$BUILD" 2>&1 | tail -20
for b in vo_tests vo_run mono_run; do [[ -x $BUILD/$b ]] || die "$b was not built"; done
echo "built: $BUILD/vo_tests $BUILD/vo_run $BUILD/mono_run"
