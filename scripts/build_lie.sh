#!/usr/bin/env bash
# build_lie.sh — build lie/ (step-6: SO(3)/SE(3) by hand) into build/lie:
# the library, lie_tests (GoogleTest, against Sophus), lie_check and lie_naive.
#
# Needs: Eigen 3.4, GoogleTest and ninja from apt (libeigen3-dev, libgtest-dev,
# ninja-build), Sophus from scripts/setup_third_party.sh sophus
# (third_party/install). Stops with the command to run when one is missing.
# Usage: scripts/build_lie.sh [--clean]
# Env: LIE_BUILD (default build/lie) — where to build
set -euo pipefail
REPO=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
BUILD=${LIE_BUILD:-$REPO/build/lie}
PREFIX=$REPO/third_party/install
die() { echo "ERROR: $*" >&2; exit 1; }
case ${1:-} in
    "") ;;
    --clean) rm -rf -- "${BUILD:?}" ;;
    *) echo "usage: scripts/build_lie.sh [--clean]" >&2; exit 2 ;;
esac
[[ -f /usr/include/eigen3/Eigen/Core ]] || die "Eigen 3 not found; sudo apt-get install libeigen3-dev"
[[ -f /usr/include/gtest/gtest.h ]] || die "GoogleTest not found; sudo apt-get install libgtest-dev"
[[ -f $PREFIX/include/sophus/so3.hpp ]] || die "Sophus not found in $PREFIX; run scripts/setup_third_party.sh sophus"
command -v ninja >/dev/null 2>&1 || die "ninja not found; sudo apt-get install ninja-build"
# build/ is git-ignored: a fresh clone has none (self-review)
mkdir -p "$BUILD"
cmake -S "$REPO/lie" -B "$BUILD" -G Ninja -DCMAKE_PREFIX_PATH="$PREFIX" > "$BUILD/configure.log" 2>&1 \
    || { cat "$BUILD/configure.log" >&2; die "cmake configure failed"; }
cmake --build "$BUILD" 2>&1 | tail -20
for b in lie_tests lie_check lie_naive; do [[ -x $BUILD/$b ]] || die "$b was not built"; done
echo "built: $BUILD/lie_tests $BUILD/lie_check $BUILD/lie_naive"
