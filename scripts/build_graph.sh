#!/usr/bin/env bash
# build_graph.sh — build graph/ (step-8: 2D pose graph in GTSAM, Schur
# complement by hand) into build/graph: the libraries, graph_tests
# (GoogleTest, against GTSAM), pose_graph_run and schur_check.
#
# Needs: Eigen 3.4, GoogleTest and ninja from apt (libeigen3-dev,
# libgtest-dev, ninja-build), GTSAM from scripts/setup_third_party.sh gtsam
# (third_party/install). Stops with the command to run when one is missing.
# Usage: scripts/build_graph.sh [--clean]
# Env: GRAPH_BUILD (default build/graph) — where to build
set -euo pipefail
REPO=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
BUILD=${GRAPH_BUILD:-$REPO/build/graph}
PREFIX=$REPO/third_party/install
die() { echo "ERROR: $*" >&2; exit 1; }
case ${1:-} in
    "") ;;
    --clean) rm -rf -- "${BUILD:?}" ;;
    *) echo "usage: scripts/build_graph.sh [--clean]" >&2; exit 2 ;;
esac
[[ -f /usr/include/eigen3/Eigen/Core ]] || die "Eigen 3 not found; sudo apt-get install libeigen3-dev"
[[ -f /usr/include/gtest/gtest.h ]] || die "GoogleTest not found; sudo apt-get install libgtest-dev"
[[ -f $PREFIX/include/gtsam/nonlinear/Marginals.h ]] || die "GTSAM not found in $PREFIX; run scripts/setup_third_party.sh gtsam"
command -v ninja >/dev/null 2>&1 || die "ninja not found; sudo apt-get install ninja-build"
mkdir -p "$BUILD"
cmake -S "$REPO/graph" -B "$BUILD" -G Ninja -DCMAKE_PREFIX_PATH="$PREFIX" \
    > "$BUILD/configure.log" 2>&1 || { cat "$BUILD/configure.log" >&2; die "cmake configure failed"; }
cmake --build "$BUILD" 2>&1 | tail -20
for b in graph_tests pose_graph_run schur_check; do [[ -x $BUILD/$b ]] || die "$b was not built"; done
echo "built: $BUILD/graph_tests $BUILD/pose_graph_run $BUILD/schur_check"
