#!/usr/bin/env bash
# px4_params_ev.sh — print step-5's PX4 parameters (scripts/px4_ev.params)
# for one variant, as NAME=VALUE lines (ROADMAP step-5, G9).
#
# Usage: scripts/px4_params_ev.sh --gps boot-off|on [--ev-ctrl 0-15]
#   --gps boot-off  GPS fusion off from boot (EKF2_GPS_CTRL 0, as in the file)
#   --gps on        GPS fusion on at boot (EKF2_GPS_CTRL 7); the run cuts it in flight
#   --ev-ctrl N     EKF2_EV_CTRL N instead of 15 (the negative test boots with 15
#                   and sets 0 in flight; N here is for a boot-time variant)
# The reasons for each value are in scripts/px4_ev.params.
set -euo pipefail
FILE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/px4_ev.params
usage() { sed -n '/^# Usage:/,/^# The reasons/p' "$0" >&2; echo "error: $*" >&2; exit 2; }
GPS= EV=
while (($#)); do
    case $1 in
        --gps) [[ $# -ge 2 ]] || usage "--gps needs a value"; GPS=$2; shift 2 ;;
        --ev-ctrl) [[ $# -ge 2 ]] || usage "--ev-ctrl needs a value"; EV=$2; shift 2 ;;
        *) usage "unknown argument '$1'" ;;
    esac
done
case $GPS in boot-off|on) ;; "") usage "--gps is required" ;; *) usage "--gps must be boot-off or on" ;; esac
if [[ -n $EV ]]; then
    [[ $EV =~ ^[0-9]+$ ]] && (( EV <= 15 )) || usage "--ev-ctrl must be 0-15 (a 4-bit mask)"
fi
while read -r name value _; do
    [[ -z $name || $name == \#* ]] && continue
    case $name in
        EKF2_GPS_CTRL) [[ $GPS == on ]] && value=7 ;;
        EKF2_EV_CTRL) [[ -n $EV ]] && value=$EV ;;
    esac
    echo "$name=$value"
done < "$FILE"
