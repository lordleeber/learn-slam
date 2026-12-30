#!/usr/bin/env bash
# px4_params_ev.sh — print step-5's PX4 parameters (scripts/px4_ev.params)
# for one variant, as NAME=VALUE lines (ROADMAP step-5, G9).
#
# Usage: scripts/px4_params_ev.sh --gps boot-off|on [--ev-ctrl 0-15] [--slam]
#   --gps boot-off  GPS fusion off from boot (EKF2_GPS_CTRL 0, as in the file)
#   --gps on        GPS fusion on at boot (EKF2_GPS_CTRL 7); the run cuts it in flight
#   --ev-ctrl N     EKF2_EV_CTRL N instead of 15 (the negative test boots with 15
#                   and sets 0 in flight; N here is for a boot-time variant)
#   --slam          step-17: the SLAM as external vision; scripts/px4_ev_slam.params
#                   replaces or adds lines (--ev-ctrl still wins)
# The reasons for each value are in scripts/px4_ev.params and px4_ev_slam.params.
set -euo pipefail
FILE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/px4_ev.params
SLAM_FILE=$(dirname "$FILE")/px4_ev_slam.params
usage() { sed -n '/^# Usage:/,/^# The reasons/p' "$0" >&2; echo "error: $*" >&2; exit 2; }
GPS= EV= SLAM=0
while (($#)); do
    case $1 in
        --gps) [[ $# -ge 2 ]] || usage "--gps needs a value"; GPS=$2; shift 2 ;;
        --ev-ctrl) [[ $# -ge 2 ]] || usage "--ev-ctrl needs a value"; EV=$2; shift 2 ;;
        --slam) SLAM=1; shift ;;
        *) usage "unknown argument '$1'" ;;
    esac
done
case $GPS in boot-off|on) ;; "") usage "--gps is required" ;; *) usage "--gps must be boot-off or on" ;; esac
if [[ -n $EV ]]; then
    [[ $EV =~ ^[0-9]+$ ]] && (( EV <= 15 )) || usage "--ev-ctrl must be 0-15 (a 4-bit mask)"
fi
declare -A OVR=()
OVR_ORDER=()
if ((SLAM)); then
    while read -r name value _; do
        [[ -z $name || $name == \#* ]] && continue
        OVR[$name]=$value
        OVR_ORDER+=("$name")
    done < "$SLAM_FILE"
fi
emit() {  # name value
    local name=$1 value=$2
    [[ $name == EKF2_GPS_CTRL && $GPS == on ]] && value=7
    [[ $name == EKF2_EV_CTRL && -n $EV ]] && value=$EV
    echo "$name=$value"
}
declare -A SEEN=()
while read -r name value _; do
    [[ -z $name || $name == \#* ]] && continue
    [[ -n ${OVR[$name]:-} ]] && value=${OVR[$name]}
    SEEN[$name]=1
    emit "$name" "$value"
done < "$FILE"
for name in "${OVR_ORDER[@]}"; do
    [[ -n ${SEEN[$name]:-} ]] || emit "$name" "${OVR[$name]}"
done
