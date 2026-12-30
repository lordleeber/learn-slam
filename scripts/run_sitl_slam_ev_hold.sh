#!/usr/bin/env bash
# run_sitl_slam_ev_hold.sh — the final chain (ROADMAP step-18, §0): PX4
# v1.17.0 SITL takes off with GPS and the live ORB-SLAM3 fused, the GPS
# fusion is cut in flight the way step-5 verified (`param set
# EKF2_GPS_CTRL 0`), and the vehicle holds in Position mode with the SLAM
# as EKF2's only horizontal aiding, then lands; 5 runs in a row.
#
# This is step-17's scripts/run_sitl_gps_square.sh with
#   --sim gz --world arena --slam MODE --ev
#   --hold SETTLE+HOLD --gps-off-at SETTLE
# (everything per run as described there: x500_stereo in the textured arena,
# the SLAM node and tools/slam_to_px4.py, PX4 with px4_params_ev.sh --gps on
# --slam, read back; tools/px4_hold_flight.py flies the hold). The first
# SETTLE simulated seconds of the hold keep GPS and SLAM together, so the
# SLAM has tracked the hover for a while before it is alone; the HOLD
# seconds after the cut are what tools/sitl_slam_hold_report.py measures.
# The default mode is stereo: in a pure hover stereo_inertial never gets the
# motion ORB-SLAM3's IMU initialisation needs ("Not enough motion for
# initializing", "bad imu flag") and resets its map every few seconds,
# each reset a new world for EKF2 (first try, 2026-12-30: 20 in 60 s).
#
# Usage: scripts/run_sitl_slam_ev_hold.sh [--runs N] [--slam stereo|stereo_inertial]
#            [--settle S] [--hold S] [--alt M] [--timeout S] [--out DIR]
#            [--fault SPEC]... [--square AT:LEG:STICK]... [--print-command]
#   defaults: --runs 5 --slam stereo --settle 30 --hold 60 --alt 5
#             --timeout 1200 (wall seconds per run; Gazebo runs at about 0.4
#             of real time with the cameras here) --out out/sitl_slam_ev_hold
#   --fault SPEC  step-19: passed on as --ev-fault (dt=MS, rot=DEG[:x|y|z],
#                 drop=AT:DUR; see run_sitl_gps_square.sh), repeatable
#   --square AT:LEG:STICK  step-21: passed on as --hold-square, a small stick
#                 square AT s into the hold (the hold includes --settle: AT
#                 below it moves with GPS, above it on the SLAM alone; the
#                 report's verdict then reads "moved after the GPS cut")
#   --print-command  print the run_sitl_gps_square.sh command and exit
# Env, exit codes: as scripts/run_sitl_gps_square.sh.
set -euo pipefail

REPO=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
FAULTS=() SQUARES=()
RUNS=5 SLAM=stereo SETTLE=30 HOLD=60 ALT=5 TIMEOUT=1200 OUT=$REPO/out/sitl_slam_ev_hold PRINT=0
usage() { sed -n '/^# Usage:/,/^# Env,/p' "$0" >&2; echo "error: $*" >&2; exit 2; }
need() { [[ $# -ge 2 && -n $2 && $2 != --* ]] || usage "$1 needs a value"; }
while (($#)); do
    case $1 in
        --runs) need "$@"; RUNS=$2; shift 2 ;;
        --slam) need "$@"; SLAM=$2; shift 2 ;;
        --settle) need "$@"; SETTLE=$2; shift 2 ;;
        --hold) need "$@"; HOLD=$2; shift 2 ;;
        --alt) need "$@"; ALT=$2; shift 2 ;;
        --timeout) need "$@"; TIMEOUT=$2; shift 2 ;;
        --out) need "$@"; OUT=$2; shift 2 ;;
        --fault) need "$@"; FAULTS+=(--ev-fault "$2"); shift 2 ;;
        --square) need "$@"; SQUARES+=(--hold-square "$2"); shift 2 ;;
        --print-command) PRINT=1; shift ;;
        *) usage "unknown argument '$1'" ;;
    esac
done
num='^([1-9][0-9]*|0)(\.[0-9]+)?$'
pos() { [[ $1 =~ $num ]] && awk -v v="$1" 'BEGIN { exit !(v > 0) }'; }
[[ $RUNS =~ ^[1-9][0-9]*$ ]] || usage "--runs must be a positive integer"
[[ $TIMEOUT =~ ^[1-9][0-9]*$ ]] || usage "--timeout must be a positive integer (s)"
case $SLAM in stereo|stereo_inertial) ;; *) usage "--slam must be stereo or stereo_inertial" ;; esac
[[ $SETTLE =~ $num ]] || usage "--settle must be a number of seconds >= 0"
pos "$HOLD" || usage "--hold must be a positive number (s)"
pos "$ALT" || usage "--alt must be a positive number (m)"
# review: %g kept 6 digits (1.00005e+06); a fixed point with the zeros trimmed
TOTAL=$(awk -v a="$SETTLE" -v b="$HOLD" 'BEGIN { x = sprintf("%.6f", a + b); sub(/0+$/, "", x); sub(/\.$/, "", x); print x }')
CMD=("$REPO/scripts/run_sitl_gps_square.sh" --sim gz --world arena --slam "$SLAM" --ev
     --hold "$TOTAL" --gps-off-at "$SETTLE" --alt "$ALT" --runs "$RUNS" --timeout "$TIMEOUT" --out "$OUT"
     "${FAULTS[@]}" "${SQUARES[@]}")
if ((PRINT)); then
    printf '%q ' "${CMD[@]}"; echo
    exit 0
fi
exec bash "${CMD[@]}"
