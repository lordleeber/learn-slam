# px4_env.sh — SOURCE this (do not run it) for the step-4 PX4 environment:
# scripts/ros2_env.sh (ROS 2 Jazzy, python3.12 shim, LOCALHOST discovery)
# plus px4_msgs from scripts/build_px4_msgs.sh, so that `import px4_msgs`
# and `ros2 topic echo /fmu/out/...` work.
#
#   source scripts/px4_env.sh          # from bash, also under set -euo pipefail
#
# ament's local_setup.bash reads unset variables like ROS's setup.bash, so
# -u is switched off while sourcing it and restored afterwards.
# Exports (unless already set): PX4_BUILD   PX4's SITL build dir (scripts/build_px4_sitl.sh)
#          XRCE_AGENT  the MicroXRCEAgent binary (setup_third_party.sh xrce_agent)
# Env: LEARN_SLAM_PX4_MSGS (default <repo>/build/ros2/px4_msgs/install),
#      LEARN_SLAM_ROS_GZ (default <repo>/build/ros2/ros_gz/install), and
#      what ros2_env.sh reads.
# shellcheck shell=bash

_lp_repo=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
# shellcheck source=ros2_env.sh
source "$_lp_repo/scripts/ros2_env.sh" || return 1
_lp_msgs=${LEARN_SLAM_PX4_MSGS:-$_lp_repo/build/ros2/px4_msgs/install}
if [[ ! -f $_lp_msgs/share/px4_msgs/local_setup.bash ]]; then
    echo "ERROR: no px4_msgs build at $_lp_msgs; run scripts/build_px4_msgs.sh" >&2
    unset _lp_repo _lp_msgs
    return 1
fi
case $- in *u*) _lp_had_u=1; set +u ;; *) _lp_had_u=0 ;; esac
# shellcheck disable=SC1091
source "$_lp_msgs/share/px4_msgs/local_setup.bash"
((_lp_had_u)) && set -u
# ros_gz from scripts/build_ros_gz.sh (plain CMake install, so no setup file
# of its own: the three paths by hand), only where it was built
_lp_rgz=${LEARN_SLAM_ROS_GZ:-$_lp_repo/build/ros2/ros_gz/install}
if [[ -d $_lp_rgz/lib ]]; then
    export AMENT_PREFIX_PATH=$_lp_rgz${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}
    export LD_LIBRARY_PATH=$_lp_rgz/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}
    export PYTHONPATH=$_lp_rgz/lib/python3.12/site-packages${PYTHONPATH:+:$PYTHONPATH}
fi
export PX4_BUILD=${PX4_BUILD:-$_lp_repo/third_party/src/px4/build/px4_sitl_default}
export XRCE_AGENT=${XRCE_AGENT:-$_lp_repo/third_party/opt/xrce_agent/bin/MicroXRCEAgent}
unset _lp_repo _lp_msgs _lp_had_u _lp_rgz
