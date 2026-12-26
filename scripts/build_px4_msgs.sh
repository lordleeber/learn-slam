#!/usr/bin/env bash
# build_px4_msgs.sh — build px4_msgs (release/1.17, fetched by
# scripts/setup_third_party.sh px4_msgs) against the ROS 2 Jazzy archive
# (ROADMAP step-4). Plain CMake, no colcon, like build_ros2_pkgs.sh: the
# archive has no colcon, and ament_cmake packages build without it.
# Output: build/ros2/px4_msgs/install (C++ and Python 3.12 bindings);
# scripts/px4_env.sh sources its share/px4_msgs/local_setup.bash.
# Incremental: CMake regenerates only what changed (a fresh build of the
# ~235 messages takes several minutes).
#
# Usage: scripts/build_px4_msgs.sh
# Env: PX4_MSGS_DIR (default third_party/src/px4_msgs), JOBS (default nproc)
# Exit: 0 built, 1 missing input or build failure, 2 usage error.
set -euo pipefail

REPO=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
SRC=${PX4_MSGS_DIR:-$REPO/third_party/src/px4_msgs}
JOBS=${JOBS:-$(nproc)}
OUT=$REPO/build/ros2/px4_msgs
die() { echo "ERROR: $*" >&2; exit 1; }
(($# == 0)) || { sed -n '/^# Usage:/,/^# Exit:/p' "$0" >&2; exit 2; }

[[ -f $SRC/package.xml && -f $SRC/CMakeLists.txt ]] \
    || die "no px4_msgs at $SRC; run scripts/setup_third_party.sh px4_msgs"
# shellcheck source=ros2_env.sh
source "$REPO/scripts/ros2_env.sh"
# CMake lists are ';'-separated, AMENT_PREFIX_PATH is ':'-separated
cmake -S "$SRC" -B "$OUT/build" -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_INSTALL_PREFIX="$OUT/install" -DCMAKE_PREFIX_PATH="${AMENT_PREFIX_PATH//:/;}"
cmake --build "$OUT/build" -j "$JOBS"
cmake --install "$OUT/build"
[[ -f $OUT/install/share/px4_msgs/local_setup.bash ]] \
    || die "install finished but $OUT/install/share/px4_msgs/local_setup.bash is missing"
echo "built: $OUT/install"
