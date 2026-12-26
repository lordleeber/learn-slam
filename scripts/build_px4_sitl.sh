#!/usr/bin/env bash
# build_px4_sitl.sh — build PX4 v1.17.0 SITL (ROADMAP step-4) in the tree that
# scripts/setup_third_party.sh fetched (third_party/src/px4, kind=source),
# with PX4's documented target `make px4_sitl_default`.
#
# The build runs PX4's Python generators (empy, jinja2, kconfiglib, ...):
# they come from the px4py venv (third_party/opt/px4-venv, pinned in
# scripts/requirements-px4-lock.txt), put first on PATH, never from the evo
# .venv or the system Python.
# Output: $PX4_DIR/build/px4_sitl_default/bin/px4 (PX4's .gitignore ignores
# build/, so the source tree stays clean for the setup script's checks).
# Incremental: PX4's ninja build redoes only what changed.
#
# --require-gz: also require the Gazebo bridge module (bin/px4-gz_bridge).
#   PX4's CMake leaves it out without a word in the result when gz-transport
#   or gz-sim are not found ("Gazebo simulation bridge module disabled");
#   the gz_* airframes would then fail only at start.
#
# Usage: scripts/build_px4_sitl.sh [--require-gz]
# Env: PX4_DIR (default third_party/src/px4), PX4_VENV (default
#   third_party/opt/px4-venv), JOBS (default nproc)
# Exit: 0 built, 1 missing input or build failure, 2 usage error.
set -euo pipefail

REPO=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
PX4=${PX4_DIR:-$REPO/third_party/src/px4}
VENV=${PX4_VENV:-$REPO/third_party/opt/px4-venv}
JOBS=${JOBS:-$(nproc)}
REQUIRE_GZ=no
die() { echo "ERROR: $*" >&2; exit 1; }
usage() { sed -n '/^# Usage:/,/^# Exit:/p' "$0" >&2; echo "error: $*" >&2; exit 2; }
while (($#)); do
    case $1 in
        --require-gz) REQUIRE_GZ=yes; shift ;;
        *) usage "unknown argument '$1'" ;;
    esac
done

[[ -f $PX4/Makefile ]] || die "no PX4 tree at $PX4; run scripts/setup_third_party.sh px4"
[[ -x $VENV/bin/python3 ]] || die "no PX4 Python venv at $VENV; run scripts/setup_third_party.sh px4py"

PATH=$VENV/bin:$PATH make -C "$PX4" -j "$JOBS" px4_sitl_default
out=$PX4/build/px4_sitl_default/bin
[[ -x $out/px4 ]] || die "make finished but $out/px4 is missing"
if [[ $REQUIRE_GZ == yes && ! -e $out/px4-gz_bridge ]]; then
    die "$out/px4-gz_bridge was not built: PX4's CMake did not find Gazebo Harmonic
  (gz-transport13, gz-sim8). Install Gazebo Harmonic, then delete
  $PX4/build/px4_sitl_default and run this again."
fi
echo "built: $out/px4"
