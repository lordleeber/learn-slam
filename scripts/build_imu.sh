#!/usr/bin/env bash
# build_imu.sh — build imu/ (step-10: IMU strapdown integration and
# preintegration by hand) into build/imu: the library, imu_tests
# (GoogleTest, against GTSAM), imu_integrate_run and preint_run.
#
# Needs: Eigen 3.4, GoogleTest and ninja from apt (libeigen3-dev,
# libgtest-dev, ninja-build), GTSAM from scripts/setup_third_party.sh gtsam
# (third_party/install). Stops with the command to run when one is missing.
# Usage: scripts/build_imu.sh [--clean]
# Env: IMU_BUILD (default build/imu) — where to build
set -euo pipefail
REPO=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
BUILD=${IMU_BUILD:-$REPO/build/imu}
PREFIX=$REPO/third_party/install
die() { echo "ERROR: $*" >&2; exit 1; }
case ${1:-} in
    "") ;;
    --clean) rm -rf -- "${BUILD:?}" ;;
    *) echo "usage: scripts/build_imu.sh [--clean]" >&2; exit 2 ;;
esac
[[ -f /usr/include/eigen3/Eigen/Core ]] || die "Eigen 3 not found; sudo apt-get install libeigen3-dev"
[[ -f /usr/include/gtest/gtest.h ]] || die "GoogleTest not found; sudo apt-get install libgtest-dev"
[[ -f $PREFIX/include/gtsam/navigation/ManifoldPreintegration.h ]] || die "GTSAM not found in $PREFIX; run scripts/setup_third_party.sh gtsam"
command -v ninja >/dev/null 2>&1 || die "ninja not found; sudo apt-get install ninja-build"
mkdir -p "$BUILD"
cmake -S "$REPO/imu" -B "$BUILD" -G Ninja -DCMAKE_PREFIX_PATH="$PREFIX" \
    > "$BUILD/configure.log" 2>&1 || { cat "$BUILD/configure.log" >&2; die "cmake configure failed"; }
cmake --build "$BUILD" 2>&1 | tail -20
for b in imu_tests imu_integrate_run preint_run; do [[ -x $BUILD/$b ]] || die "$b was not built"; done
echo "built: $BUILD/imu_tests $BUILD/imu_integrate_run $BUILD/preint_run"
