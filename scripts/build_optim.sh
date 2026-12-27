#!/usr/bin/env bash
# build_optim.sh — build optim/ (step-7: GN/LM by hand, BAL with Ceres) into
# build/optim: the libraries, optim_tests (GoogleTest, against Ceres),
# curve_fit_run and bal_solve.
#
# Needs: Eigen 3.4, GoogleTest and ninja from apt (libeigen3-dev,
# libgtest-dev, ninja-build), Ceres from scripts/setup_third_party.sh ceres
# (third_party/install; the tests also compile Ceres' own BAL residual from
# its pinned source in third_party/src/ceres/examples). Stops with the
# command to run when one is missing.
# Usage: scripts/build_optim.sh [--clean]
# Env: OPTIM_BUILD (default build/optim) — where to build
set -euo pipefail
REPO=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
BUILD=${OPTIM_BUILD:-$REPO/build/optim}
PREFIX=$REPO/third_party/install
EXAMPLES=$REPO/third_party/src/ceres/examples
die() { echo "ERROR: $*" >&2; exit 1; }
case ${1:-} in
    "") ;;
    --clean) rm -rf -- "${BUILD:?}" ;;
    *) echo "usage: scripts/build_optim.sh [--clean]" >&2; exit 2 ;;
esac
[[ -f /usr/include/eigen3/Eigen/Core ]] || die "Eigen 3 not found; sudo apt-get install libeigen3-dev"
[[ -f /usr/include/gtest/gtest.h ]] || die "GoogleTest not found; sudo apt-get install libgtest-dev"
[[ -f $PREFIX/include/ceres/ceres.h ]] || die "Ceres not found in $PREFIX; run scripts/setup_third_party.sh ceres"
[[ -f $EXAMPLES/snavely_reprojection_error.h ]] || die "Ceres source not found in $EXAMPLES; run scripts/setup_third_party.sh ceres"
command -v ninja >/dev/null 2>&1 || die "ninja not found; sudo apt-get install ninja-build"
mkdir -p "$BUILD"
cmake -S "$REPO/optim" -B "$BUILD" -G Ninja -DCMAKE_PREFIX_PATH="$PREFIX" -DCERES_EXAMPLES="$EXAMPLES" \
    > "$BUILD/configure.log" 2>&1 || { cat "$BUILD/configure.log" >&2; die "cmake configure failed"; }
cmake --build "$BUILD" 2>&1 | tail -20
for b in optim_tests curve_fit_run bal_solve; do [[ -x $BUILD/$b ]] || die "$b was not built"; done
echo "built: $BUILD/optim_tests $BUILD/curve_fit_run $BUILD/bal_solve"
