#!/usr/bin/env bash
# build_loop.sh — build loop/ (step-14: bag-of-words loop closing, pose
# graph, relocalisation) into build/loop: the library, loop_tests
# (GoogleTest, rendered synthetic scenes), loop_run and reloc_run.
#
# Needs what scripts/build_vo.sh needs (Eigen, GoogleTest, ninja, OpenCV 4,
# Ceres 2.2 in third_party/install), GTSAM 4.3 in third_party/install
# (scripts/setup_third_party.sh gtsam, as for step-8) and ORB-SLAM3's source
# (scripts/setup_third_party.sh orbslam3, as for step-2): its DBoW2 copy is
# compiled in and its Vocabulary/ORBvoc.txt is read at run time (unpacked
# from ORBvoc.txt.tar.gz there). Stops with the command to run when one is missing.
# Usage: scripts/build_loop.sh [--clean]
# Env: LOOP_BUILD (default build/loop) — where to build
set -euo pipefail
REPO=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
BUILD=${LOOP_BUILD:-$REPO/build/loop}
PREFIX=$REPO/third_party/install
ORB3=$REPO/third_party/src/orbslam3
die() { echo "ERROR: $*" >&2; exit 1; }
case ${1:-} in
    "") ;;
    --clean) rm -rf -- "${BUILD:?}" ;;
    *) echo "usage: scripts/build_loop.sh [--clean]" >&2; exit 2 ;;
esac
[[ -f /usr/include/eigen3/Eigen/Core ]] || die "Eigen 3 not found; sudo apt-get install libeigen3-dev"
[[ -f /usr/include/gtest/gtest.h ]] || die "GoogleTest not found; sudo apt-get install libgtest-dev"
[[ -f /usr/include/opencv4/opencv2/core.hpp ]] || die "OpenCV 4 not found; sudo apt-get install libopencv-dev"
command -v ninja >/dev/null 2>&1 || die "ninja not found; sudo apt-get install ninja-build"
[[ -f $PREFIX/lib/cmake/Ceres/CeresConfig.cmake ]] || die "Ceres not found in $PREFIX; run scripts/setup_third_party.sh ceres"
[[ -f $PREFIX/include/gtsam/nonlinear/Marginals.h ]] || die "GTSAM not found in $PREFIX; run scripts/setup_third_party.sh gtsam"
[[ -f $ORB3/Thirdparty/DBoW2/DBoW2/TemplatedVocabulary.h ]] || die "ORB-SLAM3 source not found; run scripts/setup_third_party.sh orbslam3"
[[ -f $ORB3/Vocabulary/ORBvoc.txt ]] || die "$ORB3/Vocabulary/ORBvoc.txt missing; tar -xf ORBvoc.txt.tar.gz in that folder (scripts/setup_third_party.sh orbslam3 does)"
mkdir -p "$BUILD"
cmake -S "$REPO/loop" -B "$BUILD" -G Ninja -DCMAKE_PREFIX_PATH="$PREFIX" \
    > "$BUILD/configure.log" 2>&1 || { cat "$BUILD/configure.log" >&2; die "cmake configure failed"; }
cmake --build "$BUILD" 2>&1 | tail -20
for b in loop_tests loop_run reloc_run; do [[ -x $BUILD/$b ]] || die "$b was not built"; done
echo "built: $BUILD/loop_tests $BUILD/loop_run $BUILD/reloc_run"
