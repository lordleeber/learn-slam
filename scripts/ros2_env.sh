# ros2_env.sh — SOURCE this (do not run it) to get the ROS 2 Jazzy environment
# that scripts/setup_third_party.sh unpacked into third_party/opt/ros2.
#
#   source scripts/ros2_env.sh          # from bash, also under set -euo pipefail
#
# It handles three things found the hard way (step-3, 2026-12-25):
#   1. ROS's setup.bash reads unset variables (COLCON_TRACE, AMENT_TRACE_...):
#      under `set -u` it stops with "unbound variable". So -u is switched off
#      while sourcing and restored afterwards.
#   2. The archive is built for Python 3.12 (Ubuntu 24.04's), and its `ros2`
#      script and setup files run plain `python3`. On a machine where python3
#      is another version (this container: 3.13 via update-alternatives),
#      rclpy fails with "No module named 'rclpy._rclpy_pybind11'". If python3
#      is not 3.12, a directory with python3 -> python3.12 goes first on PATH.
#   3. Discovery stays on this machine unless the caller already chose
#      otherwise (ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST), so a test or
#      baseline run never talks to other ROS 2 nodes on the network.
# Env: LEARN_SLAM_ROS2 (default <repo>/third_party/opt/ros2),
#      LEARN_SLAM_ROS2_PYTHON (default python3.12)
# shellcheck shell=bash

_ls_repo=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
_ls_ros=${LEARN_SLAM_ROS2:-$_ls_repo/third_party/opt/ros2}
_ls_py=${LEARN_SLAM_ROS2_PYTHON:-python3.12}
if [[ ! -f $_ls_ros/setup.bash ]]; then
    echo "ERROR: no ROS 2 at $_ls_ros (setup.bash missing); run scripts/setup_third_party.sh ros2" >&2
    return 1
fi
if ! command -v "$_ls_py" >/dev/null 2>&1; then
    echo "ERROR: $_ls_py not found; the ROS 2 Jazzy archive needs it (sudo apt-get install python3.12)" >&2
    return 1
fi
if [[ $(python3 -c 'import sys; print("%d.%d" % sys.version_info[:2])' 2>/dev/null) != 3.12 ]]; then
    # in this checkout, not a shared /tmp folder another user could own
    _ls_shim=$_ls_repo/third_party/opt/pyshim
    mkdir -p "$_ls_shim"
    ln -sfn "$(command -v "$_ls_py")" "$_ls_shim/python3"
    export PATH=$_ls_shim:$PATH
fi
case $- in *u*) _ls_had_u=1; set +u ;; *) _ls_had_u=0 ;; esac
# shellcheck disable=SC1091
source "$_ls_ros/setup.bash"
((_ls_had_u)) && set -u
export ROS_AUTOMATIC_DISCOVERY_RANGE=${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}
unset _ls_repo _ls_ros _ls_py _ls_shim _ls_had_u
