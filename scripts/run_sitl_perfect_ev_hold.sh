#!/usr/bin/env bash
# run_sitl_perfect_ev_hold.sh — PX4 v1.17.0 SITL holds position in Position
# mode on "perfect vision" with GPS off (ROADMAP step-5): Gazebo's truth
# pose (airframe 4005_gz_x500_vision, whose OdometryPublisher GZBridge turns
# into vehicle_visual_odometry) is EKF2's only horizontal aiding.
#
# Per run (<out>/run<i>/), as run_sitl_gps_square.sh (sitl_common.sh): each
# process in its own group, its own ROS_DOMAIN_ID and uXRCE-DDS port, PX4 in
# a fresh working directory (parameters and the ULog under <run>/px4):
#   1. MicroXRCEAgent; 2. the Gazebo world, PX4 with scripts/px4_params_ev.sh's
#      values as PX4_PARAM_<NAME>, each read back once PX4 is up
#      (px4_params.json); the ros_gz bridge for /clock; 3. ros2 bag record of
#      the PX4 topics; 4. tools/px4_hold_flight.py: offboard take-off to
#      --alt, Position mode, --hold simulated seconds, NAV_LAND, ends when
#      landed and disarmed; 5. everything stopped, recorder first.
# Variants:
#   --gps boot-off   EKF2_GPS_CTRL 0 from boot (the baseline)
#   --gps flight-off GPS fused at boot (EKF2_GPS_CTRL 7); 10 s into the hold
#                    `failure gps off`, 25 s into it `param set EKF2_GPS_CTRL 0`
#   --ev-off-at S    negative test: `param set EKF2_EV_CTRL 0` S s into the hold
# status: ok | flight_failed | timeout | start_failed. Evaluation from the
# ULog afterwards: tools/sitl_ev_report.py.
#
# Usage: scripts/run_sitl_perfect_ev_hold.sh [--runs N] [--gps boot-off|flight-off]
#            [--ev-off-at S] [--hold S] [--alt M] [--timeout S] [--out DIR]
#   defaults: --runs 5 --gps boot-off --hold 60 --alt 2.5 --timeout 600
#             --out out/sitl_ev_hold; --gps flight-off needs --hold >= 40 and
#             no --ev-off-at; --out must not hold an earlier batch.
# Env: PX4_BUILD, XRCE_AGENT (see scripts/px4_env.sh)
# Exit: 0 batch finished (a failed run is data, see run.json), 1 missing
#       input or a process left behind, 2 usage error; 130/143 on a signal.
set -euo pipefail

REPO=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
RUNS=5 GPS=boot-off EV_OFF= HOLD=60 ALT=2.5 TIMEOUT=600 OUT=$REPO/out/sitl_ev_hold
usage() { sed -n '/^# Usage:/,/^# Env:/p' "$0" >&2; echo "error: $*" >&2; exit 2; }
die() { echo "ERROR: $*" >&2; exit 1; }
need() { [[ $# -ge 2 && -n $2 ]] || usage "$1 needs a value"; }
while (($#)); do
    case $1 in
        --runs) need "$@"; RUNS=$2; shift 2 ;;
        --gps) need "$@"; GPS=$2; shift 2 ;;
        --ev-off-at) need "$@"; EV_OFF=$2; shift 2 ;;
        --hold) need "$@"; HOLD=$2; shift 2 ;;
        --alt) need "$@"; ALT=$2; shift 2 ;;
        --timeout) need "$@"; TIMEOUT=$2; shift 2 ;;
        --out) need "$@"; OUT=$2; shift 2 ;;
        *) usage "unknown argument '$1'" ;;
    esac
done
num='^([1-9][0-9]*|0)(\.[0-9]+)?$'
[[ $RUNS =~ ^[1-9][0-9]*$ ]] || usage "--runs must be a positive integer"
[[ $TIMEOUT =~ ^[1-9][0-9]*$ ]] || usage "--timeout must be a positive integer (s)"
case $GPS in boot-off|flight-off) ;; *) usage "--gps must be boot-off or flight-off" ;; esac
[[ $HOLD =~ $num ]] && awk -v h="$HOLD" 'BEGIN { exit !(h > 0) }' || usage "--hold must be a positive number (s)"
[[ $ALT =~ $num ]] && awk -v a="$ALT" 'BEGIN { exit !(a > 0) }' || usage "--alt must be a positive number (m)"
EVENTS=()
if [[ -n $EV_OFF ]]; then
    [[ $GPS == boot-off ]] || usage "--ev-off-at goes with --gps boot-off"
    [[ $EV_OFF =~ $num ]] && awk -v e="$EV_OFF" -v h="$HOLD" 'BEGIN { exit !(e < h) }' \
        || usage "--ev-off-at must be a number of seconds below --hold"
    EVENTS+=(--event "$EV_OFF:param set EKF2_EV_CTRL 0")
fi
if [[ $GPS == flight-off ]]; then
    awk -v h="$HOLD" 'BEGIN { exit !(h >= 40) }' || usage "--gps flight-off needs --hold >= 40"
    EVENTS+=(--event "10:failure gps off" --event "25:param set EKF2_GPS_CTRL 0")
fi

if [[ -d $OUT ]] && [[ -n $(find "$OUT" -mindepth 2 -maxdepth 2 -name run.json -print -quit) ]]; then
    die "$OUT already holds an earlier batch; give a new --out"
fi
export PX4_BUILD=${PX4_BUILD:-$REPO/third_party/src/px4/build/px4_sitl_default}
export XRCE_AGENT=${XRCE_AGENT:-$REPO/third_party/opt/xrce_agent/bin/MicroXRCEAgent}
[[ -x $PX4_BUILD/bin/px4 ]] || die "no PX4 SITL at $PX4_BUILD/bin/px4; run scripts/build_px4_sitl.sh --require-gz"
[[ -e $PX4_BUILD/bin/px4-gz_bridge ]] || die "PX4 was built without the Gazebo bridge; run scripts/build_px4_sitl.sh --require-gz"
[[ -x $XRCE_AGENT ]] || die "no MicroXRCEAgent at $XRCE_AGENT; run scripts/setup_third_party.sh xrce_agent"
command -v gz >/dev/null 2>&1 || die "Gazebo Harmonic (gz) is not installed (scripts/px4-gz.apt)"
# shellcheck source=px4_env.sh
source "$REPO/scripts/px4_env.sh" || die "the PX4 environment did not load (see above)"
ros2 pkg prefix ros_gz_bridge >/dev/null 2>&1 || die "ros_gz_bridge not found; run scripts/build_ros_gz.sh"
# shellcheck source=sitl_common.sh
source "$REPO/scripts/sitl_common.sh"
gz_load_env
install_traps
HOME_LAT=${PX4_HOME_LAT:-47.397971057728974}
HOME_LON=${PX4_HOME_LON:-8.546163739800146}
HOME_ALT=${PX4_HOME_ALT:-0}
DAEMON_BEFORE=$(pgrep -f '_ros2_daemon' || true)

# parameters (scripts/px4_ev.params); EKF2 reads these only at start
mapfile -t PARAMS < <("$REPO/scripts/px4_params_ev.sh" --gps "$([[ $GPS == flight-off ]] && echo on || echo boot-off)")
REBOOT_PARAMS=" EKF2_HGT_REF EKF2_EV_DELAY EKF2_GPS_DELAY "
PARAM_ENV=()
for kv in "${PARAMS[@]}"; do PARAM_ENV+=("PX4_PARAM_$kv"); done

mkdir -p "$OUT"
OUT=$(cd "$OUT" && pwd)
{
    echo "{"
    echo "  \"date_utc\": \"$(date -u +%Y-%m-%dT%H:%M:%SZ)\", \"runs\": $RUNS, \"gps\": \"$GPS\","
    echo "  \"ev_off_at_s\": ${EV_OFF:-null}, \"hold_s\": $HOLD, \"alt_m\": $ALT, \"timeout_s\": $TIMEOUT, \"nproc\": $(nproc),"
    echo "  \"px4_commit\": \"$(git -C "$PX4_BUILD/../.." rev-parse HEAD 2>/dev/null || printf unknown)\","
    echo "  \"airframe\": \"4005_gz_x500_vision\", \"world_origin\": [$HOME_LAT, $HOME_LON, $HOME_ALT],"
    echo "  \"gz_sim\": \"$(gz sim --versions 2>/dev/null | head -1 || true)\""
    echo "}"
} > "$OUT/meta.json"

GZ_WORLD=default
MODEL=x500_vision_0
TOPICS=(/fmu/out/vehicle_local_position_v1 /fmu/out/vehicle_odometry /fmu/out/vehicle_status_v1
        /fmu/out/estimator_status_flags /fmu/out/vehicle_land_detected /fmu/in/manual_control_input
        /fmu/in/vehicle_command /clock)

read_back() {  # dir -> writes px4_params.json; 1 if a reboot parameter is wrong
    local d=$1 kv name want got bad=0
    echo "{" > "$d/px4_params.json.tmp"
    local first=1
    for kv in "${PARAMS[@]}"; do
        name=${kv%%=*} want=${kv#*=}
        got=$(px4_cmd "$d" param show "$name" 2>/dev/null | awk -v n="$name" '$0 ~ n" \\[" { print $NF; exit }' || true)
        if ! awk -v a="$got" -v b="$want" 'BEGIN { exit !(a != "" && a + 0 == b + 0) }'; then
            echo "param $name is '$got', wanted $want" >> "$d/px4_param.log"
            if [[ $REBOOT_PARAMS == *" $name "* ]]; then bad=1
            else
                px4_cmd "$d" param set "$name" "$want" >> "$d/px4_param.log" 2>&1 || bad=1
                got=$(px4_cmd "$d" param show "$name" 2>/dev/null | awk -v n="$name" '$0 ~ n" \\[" { print $NF; exit }' || true)
                # compare again: a set that did not take must not pass (self-review)
                awk -v a="$got" -v b="$want" 'BEGIN { exit !(a != "" && a + 0 == b + 0) }' || bad=1
            fi
        fi
        (( first )) || echo "," >> "$d/px4_params.json.tmp"
        first=0
        printf '  "%s": %s' "$name" "${got:-null}" >> "$d/px4_params.json.tmp"
    done
    printf '\n}\n' >> "$d/px4_params.json.tmp"
    mv "$d/px4_params.json.tmp" "$d/px4_params.json"
    return "$bad"
}

start_sim() {  # dir port dom -> sets SIM_PGS; 1 if something never came up
    local d=$1 port=$2 dom=$3
    gz_genv "learnslam_ev_$$_$RUN_NO" "$PX4_GZ_MODELS"   # x500_vision is one of PX4's models
    start_gz_world "$d" "$GZ_WORLD" no || return 1   # no camera: no rendering
    start_px4 "$d" "$port" "$dom" PX4_GZ_STANDALONE=1 PX4_GZ_WORLD="$GZ_WORLD" PX4_SYS_AUTOSTART=4005 \
        PX4_HOME_LAT="$HOME_LAT" PX4_HOME_LON="$HOME_LON" PX4_HOME_ALT="$HOME_ALT" "${PARAM_ENV[@]}" || return 1
    # no ground station: see run_sitl_gps_square.sh
    px4_cmd "$d" param set NAV_DLL_ACT 0 >> "$d/px4_param.log" 2>&1 || return 1
    read_back "$d" || { echo "  a parameter that needs a reboot is wrong (see $d/px4_param.log)" >&2; return 1; }
    ( exec setsid env "${GENV[@]}" ROS_DOMAIN_ID="$dom" ROS_LOG_DIR="$d/roslog" \
        ros2 run ros_gz_bridge parameter_bridge "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock" \
        > "$d/bridge.log" 2>&1 ) &
    track "$!"
}

RUN_NO=0
run_one() {  # i
    local i=$1 d=$OUT/run$1 dom port agent_pg rec_pg flight_pg status=ok rc=0 t0 t1 deadline g
    rm -rf -- "${d:?}"
    mkdir -p "$d/roslog"
    RUN_NO=$((RUN_NO + 1))
    dom=$(( ($$ + RUN_NO) % 100 + 1 ))
    port=$(( 8888 + ($$ + RUN_NO) % 1000 ))
    echo "[run] $i/$RUNS (--gps $GPS${EV_OFF:+, EKF2_EV_CTRL 0 at ${EV_OFF} s}, ROS_DOMAIN_ID $dom, port $port)"
    t0=$(date +%s.%N)
    deadline=$(( $(date +%s) + TIMEOUT ))
    ( exec setsid "$XRCE_AGENT" udp4 -p "$port" > "$d/agent.log" 2>&1 ) &
    agent_pg=$!; ACTIVE+=("$agent_pg")
    SIM_PGS=()
    local started=yes
    start_sim "$d" "$port" "$dom" || started=no
    # start_gz_world / start_px4 / track put each group in ACTIVE as it starts
    ( exec setsid env ROS_DOMAIN_ID="$dom" ROS_LOG_DIR="$d/roslog" ros2 bag record -s mcap \
        -o "$d/bag" "${TOPICS[@]}" > "$d/bag_record.log" 2>&1 ) &
    rec_pg=$!; ACTIVE+=("$rec_pg")
    ( exec setsid env ROS_DOMAIN_ID="$dom" ROS_LOG_DIR="$d/roslog" python3 "$REPO/tools/px4_hold_flight.py" \
        --out "$d/flight.json" --alt "$ALT" --hold "$HOLD" --timeout "$TIMEOUT" \
        --px4-bin "$PX4_BUILD/bin" --px4-cwd "$d/px4" "${EVENTS[@]}" > "$d/flight.log" 2>&1 ) &
    flight_pg=$!; ACTIVE+=("$flight_pg")
    if [[ $started == no ]]; then status=start_failed; echo "  the simulator did not start (see $d)" >&2; fi
    while [[ $status == ok ]] && kill -0 "$flight_pg" 2>/dev/null; do
        if (( $(date +%s) >= deadline )); then status=timeout; break; fi
        for g in "$agent_pg" "${SIM_PGS[@]}" "$rec_pg"; do
            if dead "$g"; then status=start_failed; echo "  a process ended early (group $g)" >&2; break 2; fi
        done
        sleep 0.5
    done
    if [[ $status != ok ]]; then kill_group "$flight_pg" INT || true; fi
    wait "$flight_pg" || rc=$?
    if [[ $status == ok && $rc -ne 0 ]]; then status=flight_failed; fi
    kill_group "$rec_pg" INT 20 || true
    for g in "${SIM_PGS[@]}"; do kill_group "$g" INT || true; done
    kill_group "$agent_pg" INT || true
    kill_active
    t1=$(date +%s.%N)
    local flight='{}' params='{}'
    [[ -s $d/flight.json ]] && flight=$(cat "$d/flight.json")
    [[ -s $d/px4_params.json ]] && params=$(cat "$d/px4_params.json")
    {
        echo "{"
        echo "  \"run\": $i, \"status\": \"$status\", \"flight_rc\": $rc, \"gps\": \"$GPS\","
        echo "  \"wall_s\": $(awk -v a="$t0" -v b="$t1" 'BEGIN { printf "%.2f", b - a }'),"
        echo "  \"ros_domain_id\": $dom, \"uxrce_port\": $port,"
        echo "  \"gz_start_attempts\": $(cat "$d/gz_start_attempts" 2>/dev/null || echo null),"
        echo "  \"params\": $params,"
        echo "  \"flight\": $flight,"
        echo "  \"bag\": {\"topics\": $(bag_counts "$d/bag")}"
        echo "}"
    } > "$d/run.json"
    echo "  status $status ($(awk -v a="$t0" -v b="$t1" 'BEGIN { printf "%.0f", b - a }') s)"
}

for i in $(seq 1 "$RUNS"); do run_one "$i"; done
check_leftovers || exit 1
echo "done: $OUT"
