#!/usr/bin/env bash
# build_vio.sh — build vio/ (step-15: OpenVINS on EuRoC from disk) into
# build/vio: learn_slam_vio, vio_tests (GoogleTest) and openvins_euroc.
#
# Needs OpenVINS in third_party/opt/openvins (scripts/setup_third_party.sh
# openvins; it needs Ceres in third_party/install and the Boost filesystem,
# thread, system and date_time libraries), Eigen, GoogleTest, OpenCV 4, ninja.
# Stops with the command to run when one is missing.
# Usage: scripts/build_vio.sh [--clean]
# Env: VIO_BUILD (default build/vio) — where to build
set -euo pipefail
REPO=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
BUILD=${VIO_BUILD:-$REPO/build/vio}
PREFIX=$REPO/third_party/install
OV=$REPO/third_party/opt/openvins
die() { echo "ERROR: $*" >&2; exit 1; }
case ${1:-} in
    "") ;;
    --clean) rm -rf -- "${BUILD:?}" ;;
    *) echo "usage: scripts/build_vio.sh [--clean]" >&2; exit 2 ;;
esac
[[ -f /usr/include/eigen3/Eigen/Core ]] || die "Eigen 3 not found; sudo apt-get install libeigen3-dev"
[[ -f /usr/include/gtest/gtest.h ]] || die "GoogleTest not found; sudo apt-get install libgtest-dev"
[[ -f /usr/include/opencv4/opencv2/core.hpp ]] || die "OpenCV 4 not found; sudo apt-get install libopencv-dev"
[[ -e /usr/lib/x86_64-linux-gnu/libboost_filesystem.so ]] || die "Boost filesystem not found; sudo apt-get install libboost-filesystem-dev"
command -v ninja >/dev/null 2>&1 || die "ninja not found; sudo apt-get install ninja-build"
[[ -f $PREFIX/lib/cmake/Ceres/CeresConfig.cmake ]] || die "Ceres not found in $PREFIX; run scripts/setup_third_party.sh ceres"
[[ -f $OV/lib/libov_msckf_lib.so ]] || die "OpenVINS not found in $OV; run scripts/setup_third_party.sh openvins"
mkdir -p "$BUILD"
cmake -S "$REPO/vio" -B "$BUILD" -G Ninja -DCMAKE_PREFIX_PATH="$PREFIX" -DOPENVINS="$OV" \
    > "$BUILD/configure.log" 2>&1 || { cat "$BUILD/configure.log" >&2; die "cmake configure failed"; }
cmake --build "$BUILD" 2>&1 | tail -20
for b in vio_tests openvins_euroc; do [[ -x $BUILD/$b ]] || die "$b was not built"; done
echo "built: $BUILD/vio_tests $BUILD/openvins_euroc"
