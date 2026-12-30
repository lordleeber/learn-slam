#!/usr/bin/env bash
# build_ros2_pkgs.sh — build this repo's ROS 2 package ros2/learn_slam_orbslam3
# against the ROS 2 Jazzy archive and the ORB-SLAM3 that
# scripts/setup_third_party.sh built (ROADMAP step-3).
#
# Plain CMake, no colcon (colcon is not part of the binary archive, and the
# nodes are run straight from the build tree by scripts/run_ros2_euroc.sh).
# Output: build/ros2/learn_slam_orbslam3/{orbslam3_node,fake_slam_node,openvins_node}
#   orbslam3_node: links third_party/src/orbslam3 (GPLv3 applies to it);
#   fake_slam_node: same node, scripted engine, for the tests;
#   feature_health_test (step-21): checks the OpenVINS node's health check;
#   openvins_node (step-20): same node with OpenVINS, built when
#     third_party/opt/openvins exists (scripts/setup_third_party.sh openvins,
#     step-15; GPLv3 applies to it).
# Incremental: CMake rebuilds what changed; run it after every edit.
#
# Usage: scripts/build_ros2_pkgs.sh [--fake-only] [--build-dir DIR]
# Env: ORBSLAM3_DIR (default third_party/src/orbslam3), OPENVINS_DIR (default
#      third_party/opt/openvins), JOBS (default nproc)
# Exit: 0 built, 1 missing input or build failure, 2 usage error.
set -euo pipefail

REPO=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
ORB=${ORBSLAM3_DIR:-$REPO/third_party/src/orbslam3}
OV=${OPENVINS_DIR:-$REPO/third_party/opt/openvins}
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
    if [[ -s $OV/lib/libov_msckf_lib.so ]]; then
        args+=(-DOPENVINS_DIR="$OV")
    else
        echo "note: no OpenVINS in $OV (scripts/setup_third_party.sh openvins): openvins_node not built" >&2
        args+=(-DOPENVINS_DIR=)
    fi
else
    args+=(-DORBSLAM3_DIR= -DOPENVINS_DIR=)   # cached values from an earlier full build would build them
fi
# an executable this build does not make again would stay behind, linked to
# libraries that may be gone, and SLAM_NODE could still pick it
[[ " ${args[*]} " == *" -DORBSLAM3_DIR= "* ]] && rm -f "$BUILD/orbslam3_node"
[[ " ${args[*]} " == *" -DOPENVINS_DIR= "* ]] && rm -f "$BUILD/openvins_node"
cmake -S "$REPO/ros2/learn_slam_orbslam3" -B "$BUILD" "${args[@]}"
cmake --build "$BUILD" -j "$JOBS"
exes=(fake_slam_node feature_health_test)
if [[ $FAKE_ONLY == no ]]; then
    exes+=(orbslam3_node)
    [[ -s $OV/lib/libov_msckf_lib.so ]] && exes+=(openvins_node)
fi
for exe in "${exes[@]}"; do
    [[ -x $BUILD/$exe ]] || die "build finished but $BUILD/$exe is missing"
    if ldd "$BUILD/$exe" | grep -q 'not found'; then
        die "$BUILD/$exe cannot load its libraries:
$(ldd "$BUILD/$exe" | grep 'not found')"
    fi
done
echo "built: $BUILD"
