#!/usr/bin/env bash
# build_ros_gz.sh — build ros_gz_bridge (ros_gz 1.0.25, ROS 2 Jazzy) and the
# packages it needs that the ROS 2 Jazzy archive lacks (ROADMAP step-4),
# against the archive and the system's Gazebo Harmonic (scripts/px4-gz.apt).
# Sources: fetched by scripts/setup_third_party.sh (kind=source, pinned in
# scripts/third_party.lock). Plain CMake, no colcon, in dependency order,
# all into one prefix: build/ros2/ros_gz/install (scripts/px4_env.sh puts it
# on AMENT_PREFIX_PATH, LD_LIBRARY_PATH and PYTHONPATH).
# The gz_*_vendor packages find gz-msgs10 / gz-transport13 / gz-tools2 on
# the system and build nothing of their own ("Skipping vendor package
# build ... already satisfied" in their configure output).
# Incremental: CMake redoes what changed; tests are not built.
#
# Usage: scripts/build_ros_gz.sh
# Env: LEARN_SLAM_THIRD_PARTY (default third_party), JOBS (default nproc)
# Exit: 0 built, 1 missing input or build failure, 2 usage error.
set -euo pipefail

REPO=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
TP=${LEARN_SLAM_THIRD_PARTY:-$REPO/third_party}
JOBS=${JOBS:-$(nproc)}
OUT=$REPO/build/ros2/ros_gz
die() { echo "ERROR: $*" >&2; exit 1; }
(($# == 0)) || { sed -n '/^# Usage:/,/^# Exit:/p' "$0" >&2; exit 2; }

# source dir (under third_party/src) : package path inside it, in build order
PKGS=(gz_tools_vendor:. gz_msgs_vendor:. gz_transport_vendor:. actuator_msgs:.
      gps_umd:gps_msgs marine_msgs:marine_acoustic_msgs vision_msgs:vision_msgs
      ros_gz:ros_gz_interfaces ros_gz:ros_gz_bridge)
for e in "${PKGS[@]}"; do
    src=$TP/src/${e%%:*}/${e#*:}
    [[ -f $src/package.xml ]] || die "no ${e%%:*} at $TP/src/${e%%:*}; run scripts/setup_third_party.sh ${e%%:*}"
done
command -v gz >/dev/null 2>&1 || die "Gazebo Harmonic is not installed (scripts/px4-gz.apt)"

# shellcheck source=ros2_env.sh
source "$REPO/scripts/ros2_env.sh"
P=$OUT/install
mkdir -p "$P" "$OUT/build"
export AMENT_PREFIX_PATH=$P:$AMENT_PREFIX_PATH
for e in "${PKGS[@]}"; do
    src=$TP/src/${e%%:*}/${e#*:}
    name=$(basename "$(cd "$src" && pwd)")
    echo "[build] $name"
    cmake -S "$src" -B "$OUT/build/$name" -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
        -DCMAKE_INSTALL_PREFIX="$P" -DCMAKE_PREFIX_PATH="${AMENT_PREFIX_PATH//:/;}" > "$OUT/build/$name.configure.log" 2>&1 \
        || { tail -30 "$OUT/build/$name.configure.log" >&2; die "$name: configure failed (see $OUT/build/$name.configure.log)"; }
    cmake --build "$OUT/build/$name" -j "$JOBS" > "$OUT/build/$name.build.log" 2>&1 \
        || { grep -m 10 -i "error" "$OUT/build/$name.build.log" >&2; die "$name: build failed (see $OUT/build/$name.build.log)"; }
    cmake --install "$OUT/build/$name" > /dev/null
done
exe=$P/lib/ros_gz_bridge/parameter_bridge
[[ -x $exe ]] || die "build finished but $exe is missing"
echo "built: $P"
