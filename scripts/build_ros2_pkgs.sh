#!/usr/bin/env bash
# build_ros2_pkgs.sh — build this repo's ROS 2 package ros2/learn_slam_orbslam3
# against the ROS 2 Jazzy archive and the ORB-SLAM3 that
# scripts/setup_third_party.sh built (ROADMAP step-3).
#
# Plain CMake, no colcon (colcon is not part of the binary archive, and the
# nodes are run straight from the build tree by scripts/run_ros2_euroc.sh).
# Output: build/ros2/learn_slam_orbslam3/{orbslam3_node,fake_slam_node}
#   orbslam3_node: links third_party/src/orbslam3 (GPLv3 applies to it);
#   fake_slam_node: same node, scripted engine, for the tests.
# Incremental: CMake rebuilds what changed; run it after every edit.
#
# Usage: scripts/build_ros2_pkgs.sh [--fake-only] [--build-dir DIR]
# Env: ORBSLAM3_DIR (default third_party/src/orbslam3), JOBS (default nproc)
# Exit: 0 built, 1 missing input or build failure, 2 usage error.
set -euo pipefail

REPO=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
ORB=${ORBSLAM3_DIR:-$REPO/third_party/src/orbslam3}
JOBS=${JOBS:-$(nproc)}
BUILD=$REPO/build/ros2/learn_slam_orbslam3
FAKE_ONLY=no
die() { echo "ERROR: $*" >&2; exit 1; }
usage() { sed -n '/^# Usage:/,/^# Exit:/p' "$0" >&2; echo "error: $*" >&2; exit 2; }
while (($#)); do
    case $1 in
        --fake-only) FAKE_ONLY=yes; shift ;;
        --build-dir) [[ $# -ge 2 ]] || usage "$1 needs a value"; BUILD=$2; shift 2 ;;
        *) usage "unknown argument '$1'" ;;
    esac
done

# shellcheck source=ros2_env.sh
source "$REPO/scripts/ros2_env.sh"

args=(-DCMAKE_BUILD_TYPE=Release)
if [[ $FAKE_ONLY == no ]]; then
    for f in lib/libORB_SLAM3.so Thirdparty/DBoW2/lib/libDBoW2.so Thirdparty/g2o/lib/libg2o.so; do
        [[ -s $ORB/$f ]] || die "ORB-SLAM3 not built ($ORB/$f missing); run scripts/setup_third_party.sh orbslam3"
    done
    grep -q GetCurrentFrameImuPose "$ORB/include/System.h" \
        || die "$ORB lacks patches/orbslam3/0004 (System::GetCurrentFrameImuPose); run scripts/setup_third_party.sh orbslam3"
    # CMake lists are ';'-separated, AMENT_PREFIX_PATH is ':'-separated
    args+=(-DORBSLAM3_DIR="$ORB" -DCMAKE_PREFIX_PATH="$REPO/third_party/install;${AMENT_PREFIX_PATH//:/;}")
else
    args+=(-DORBSLAM3_DIR=)   # a cached value from an earlier full build would build orbslam3_node
fi
cmake -S "$REPO/ros2/learn_slam_orbslam3" -B "$BUILD" "${args[@]}"
cmake --build "$BUILD" -j "$JOBS"
for exe in fake_slam_node $([[ $FAKE_ONLY == no ]] && echo orbslam3_node); do
    [[ -x $BUILD/$exe ]] || die "build finished but $BUILD/$exe is missing"
    if ldd "$BUILD/$exe" | grep -q 'not found'; then
        die "$BUILD/$exe cannot load its libraries:
$(ldd "$BUILD/$exe" | grep 'not found')"
    fi
done
echo "built: $BUILD"
