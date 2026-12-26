#!/usr/bin/env bash
# run_sitl_gps_square.sh — PX4 v1.17.0 SITL flies a 20 m square in GPS mode,
# by itself, and everything is recorded (ROADMAP step-4, the GPS baseline).
#
# Per run (<out>/run<i>/), each process in its own process group (setsid),
# its own ROS_DOMAIN_ID (PX4's rcS copies it into UXRCE_DDS_DOM_ID) and its
# own uXRCE-DDS UDP port (PX4_UXRCE_DDS_PORT), PX4 in a fresh working
# directory (parameters and the ULog under <run>/px4):
#   1. MicroXRCEAgent udp4 on that port;
#   2. the simulator and PX4: --sim sih = PX4's built-in SIH quadrotor
#      (airframe 10040, no Gazebo: no cameras, no truth; for the tests and
#      to check the flight logic); --sim gz = Gazebo Harmonic with the
#      repo's x500_stereo model (sim/models), the step-4 baseline;
#   3. ros2 bag record (MCAP) of the PX4 topics (and with gz the bridged
#      stereo images, IMU, clock and truth pose);
#   4. tools/px4_square_flight.py: offboard take-off to --alt, the square,
#      NAV_LAND, ends when landed and disarmed (flight.json);
#   5. the recorder gets SIGINT first (it closes the bag), then PX4, then the
#      agent; each group must be gone (rule 8). A run not finished after
#      --timeout s is stopped the same way (status timeout).
# status: ok | flight_failed (the node reported a failure) | timeout |
#   start_failed (a process died before the flight could start).
# run.json: status, the flight's result and phase times, wall time, the
#   bag's message count per topic. Evaluation (GPS error, sensor rates) is
#   done afterwards from the bags (tools/sitl_gps_report.py).
#
# Usage: scripts/run_sitl_gps_square.sh [--sim gz|sih] [--runs N]
#            [--timeout SECONDS] [--out DIR] [--side M] [--alt M]
#   defaults: --sim gz --runs 3 --timeout 600 --out out/sitl_gps_square
#             --side 20 --alt 5
#   --out must not hold an earlier batch.
# Env: PX4_BUILD, XRCE_AGENT (see scripts/px4_env.sh), PX4_HOME_LAT/LON/ALT
#      (PX4's own defaults if unset)
# Exit: 0 batch finished (a failed run is data, see run.json), 1 missing
#       input or a process left behind, 2 usage error; on SIGINT/SIGTERM it
#       kills the running groups and exits 130/143.
set -euo pipefail

REPO=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
SIM=gz RUNS=3 TIMEOUT=600 OUT=$REPO/out/sitl_gps_square SIDE=20 ALT=5
usage() { sed -n '/^# Usage:/,/^# Env:/p' "$0" >&2; echo "error: $*" >&2; exit 2; }
die() { echo "ERROR: $*" >&2; exit 1; }
need() { [[ $# -ge 2 && -n $2 ]] || usage "$1 needs a value"; }
while (($#)); do
    case $1 in
        --sim) need "$@"; SIM=$2; shift 2 ;;
        --runs) need "$@"; RUNS=$2; shift 2 ;;
        --timeout) need "$@"; TIMEOUT=$2; shift 2 ;;
        --out) need "$@"; OUT=$2; shift 2 ;;
        --side) need "$@"; SIDE=$2; shift 2 ;;
        --alt) need "$@"; ALT=$2; shift 2 ;;
        *) usage "unknown argument '$1'" ;;
    esac
done
case $SIM in gz|sih) ;; *) usage "--sim must be gz or sih" ;; esac
[[ $RUNS =~ ^[1-9][0-9]*$ ]] || usage "--runs must be a positive integer"
[[ $TIMEOUT =~ ^[1-9][0-9]*$ ]] || usage "--timeout must be a positive integer (s)"
# plain positive decimals: they go into meta.json as JSON numbers
for v in "--side:$SIDE" "--alt:$ALT"; do
    [[ ${v#*:} =~ ^([1-9][0-9]*|0)(\.[0-9]+)?$ && ${v#*:} != 0 ]] || usage "${v%%:*} must be a positive number (m)"
done

if [[ -d $OUT ]] && [[ -n $(find "$OUT" -mindepth 2 -maxdepth 2 -name run.json -print -quit) ]]; then
    die "$OUT already holds an earlier batch; give a new --out"
fi
# PX4 and the agent first (px4_env.sh keeps these if set): its own error
# about px4_msgs would hide the hint for a missing PX4 build
export PX4_BUILD=${PX4_BUILD:-$REPO/third_party/src/px4/build/px4_sitl_default}
export XRCE_AGENT=${XRCE_AGENT:-$REPO/third_party/opt/xrce_agent/bin/MicroXRCEAgent}
[[ -x $PX4_BUILD/bin/px4 ]] || die "no PX4 SITL at $PX4_BUILD/bin/px4; run scripts/build_px4_sitl.sh"
[[ -x $XRCE_AGENT ]] || die "no MicroXRCEAgent at $XRCE_AGENT; run scripts/setup_third_party.sh xrce_agent"
# shellcheck source=px4_env.sh
source "$REPO/scripts/px4_env.sh" || die "the PX4 environment did not load (see above)"
if [[ $SIM == gz ]]; then
    command -v gz >/dev/null 2>&1 || die "Gazebo Harmonic (gz) is not installed (scripts/px4-gz.apt); --sim gz needs it"
    [[ -e $PX4_BUILD/bin/px4-gz_bridge ]] || die "PX4 was built without the Gazebo bridge; run scripts/build_px4_sitl.sh --require-gz"
    [[ -f $PX4_BUILD/etc/init.d-posix/airframes/4090_gz_x500_stereo ]] \
        || die "PX4 lacks airframe 4090_gz_x500_stereo (patches/px4/0001); run scripts/setup_third_party.sh px4, then scripts/build_px4_sitl.sh --require-gz"
    ros2 pkg prefix ros_gz_bridge >/dev/null 2>&1 || die "ros_gz_bridge not found; run scripts/build_ros_gz.sh"
    # PX4's gz_env.sh appends to variables that may be unset (set -u)
    GZ_SIM_RESOURCE_PATH=${GZ_SIM_RESOURCE_PATH:-} GZ_SIM_SYSTEM_PLUGIN_PATH=${GZ_SIM_SYSTEM_PLUGIN_PATH:-}
    # shellcheck disable=SC1091
    source "$PX4_BUILD/rootfs/gz_env.sh"
fi
# the Gazebo world's origin (default.sdf's spherical_coordinates), given to
# PX4 too (px4-rc.gzsim sets it in Gazebo), so the truth's origin is known
HOME_LAT=${PX4_HOME_LAT:-47.397971057728974}
HOME_LON=${PX4_HOME_LON:-8.546163739800146}
HOME_ALT=${PX4_HOME_ALT:-0}
DAEMON_BEFORE=$(pgrep -f '_ros2_daemon' || true)

# ---- process groups (rule 8), as run_ros2_euroc.sh ---------------------------
ACTIVE=()
LEFT=()
gone() { ! kill -0 -- "-$1" 2>/dev/null; }
kill_group() {  # pgid [signal [grace_s]]: signal (TERM), grace (10 s), KILL; 0 once empty
    local g=$1 sig=${2:-TERM} grace=${3:-10} i
    gone "$g" && return 0
    kill "-$sig" -- "-$g" 2>/dev/null || return 0
    for i in $(seq 1 $((grace * 5))); do gone "$g" && return 0; sleep 0.2; done
    kill -KILL -- "-$g" 2>/dev/null || return 0
    for i in $(seq 1 25); do gone "$g" && return 0; sleep 0.2; done
    return 1
}
kill_active() {
    local g
    for g in "${ACTIVE[@]}"; do kill_group "$g" || LEFT+=("$g"); done
    ACTIVE=()
}
on_signal() { trap - INT TERM; kill_active; echo "interrupted: killed the running groups" >&2; exit "$1"; }
trap 'on_signal 130' INT
trap 'on_signal 143' TERM
trap 'kill_active' EXIT

mkdir -p "$OUT"
OUT=$(cd "$OUT" && pwd)
{
    echo "{"
    echo "  \"date_utc\": \"$(date -u +%Y-%m-%dT%H:%M:%SZ)\", \"sim\": \"$SIM\", \"runs\": $RUNS,"
    echo "  \"timeout_s\": $TIMEOUT, \"side_m\": $SIDE, \"alt_m\": $ALT, \"nproc\": $(nproc),"
    echo "  \"px4_commit\": \"$(git -C "$PX4_BUILD/../.." rev-parse HEAD 2>/dev/null || printf unknown)\","
    echo "  \"world_origin\": [$HOME_LAT, $HOME_LON, $HOME_ALT], \"gz_sim\": \"$(gz sim --versions 2>/dev/null | head -1 || true)\""
    echo "}"
} > "$OUT/meta.json"

TOPICS_PX4=(/fmu/out/vehicle_local_position_v1 /fmu/out/vehicle_odometry /fmu/out/vehicle_status_v1
            /fmu/out/vehicle_gps_position /fmu/out/vehicle_global_position /fmu/out/vehicle_land_detected
            /fmu/out/sensor_combined /fmu/in/trajectory_setpoint /fmu/in/vehicle_command)

start_sim_sih() {  # dir port dom -> sets SIM_PGS
    local d=$1 port=$2 dom=$3
    mkdir -p "$d/px4"
    ( cd "$d/px4" && exec setsid env ROS_DOMAIN_ID="$dom" PX4_UXRCE_DDS_PORT="$port" \
        PX4_SYS_AUTOSTART=10040 HEADLESS=1 "$PX4_BUILD/bin/px4" "$PX4_BUILD/etc" \
        -s etc/init.d-posix/rcS -d > "$d/px4.log" 2>&1 ) &
    SIM_PGS=("$!")
}

# Gazebo: PX4's own gz environment (build/.../rootfs/gz_env.sh: worlds,
# PX4's models and plugins), with the repo's sim/models first, so the
# airframe 4090_gz_x500_stereo (patches/px4/0001) spawns sim/models/x500_stereo.
# The world is started here, not by PX4 (PX4_GZ_STANDALONE=1), because
# cameras without a display need `--headless-rendering` (EGL), which PX4's
# px4-rc.gzsim does not pass. GZ_PARTITION keeps each run's gz-transport
# topics apart; GZ_IP=127.0.0.1 keeps them on this machine.
GZ_WORLD=default
MODEL=x500_stereo_0
GZ_BRIDGE_TOPICS=(
    "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"
    "/stereo/left/image_raw@sensor_msgs/msg/Image[gz.msgs.Image"
    "/stereo/right/image_raw@sensor_msgs/msg/Image[gz.msgs.Image"
    "/stereo/left/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo"
    "/stereo/right/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo"
    "/stereo/imu@sensor_msgs/msg/Imu[gz.msgs.IMU"
    "/model/$MODEL/pose@geometry_msgs/msg/PoseStamped[gz.msgs.Pose"
)
TOPICS_GZ=(/clock /stereo/left/image_raw /stereo/right/image_raw /stereo/left/camera_info
           /stereo/right/camera_info /stereo/imu "/model/$MODEL/pose")
start_sim_gz() {  # dir port dom -> sets SIM_PGS; returns 1 if the world never came up
    local d=$1 port=$2 dom=$3 i
    local -a genv=(GZ_IP=127.0.0.1 GZ_PARTITION="learnslam_$$_$RUN_NO"
        PX4_GZ_MODELS="$REPO/sim/models" GZ_SIM_RESOURCE_PATH="$REPO/sim/models:$PX4_GZ_MODELS:$PX4_GZ_WORLDS"
        GZ_SIM_SYSTEM_PLUGIN_PATH="$PX4_GZ_PLUGINS" GZ_SIM_SERVER_CONFIG_PATH="$PX4_GZ_SERVER_CONFIG")
    ( exec setsid env "${genv[@]}" gz sim -s -r --headless-rendering -v 2 "$PX4_GZ_WORLDS/$GZ_WORLD.sdf" \
        > "$d/gz.log" 2>&1 ) &
    SIM_PGS=("$!")
    # read the whole list first: `gz topic -l | grep -q` under pipefail can
    # fail with SIGPIPE although the topic is there (self-review)
    local up=no topics
    for i in $(seq 1 120); do
        topics=$(env "${genv[@]}" gz topic -l 2>/dev/null || true)
        if grep -q "^/world/$GZ_WORLD/clock" <<< "$topics"; then up=yes; break; fi
        if gone "${SIM_PGS[0]}"; then return 1; fi
        sleep 0.5
    done
    [[ $up == yes ]] || return 1
    mkdir -p "$d/px4"
    ( cd "$d/px4" && exec setsid env "${genv[@]}" ROS_DOMAIN_ID="$dom" PX4_UXRCE_DDS_PORT="$port" \
        PX4_GZ_STANDALONE=1 PX4_GZ_WORLD="$GZ_WORLD" PX4_SYS_AUTOSTART=4090 HEADLESS=1 \
        PX4_HOME_LAT="$HOME_LAT" PX4_HOME_LON="$HOME_LON" PX4_HOME_ALT="$HOME_ALT" \
        "$PX4_BUILD/bin/px4" "$PX4_BUILD/etc" -s etc/init.d-posix/rcS -d > "$d/px4.log" 2>&1 ) &
    SIM_PGS+=("$!")
    # No ground station here: x500's airframe sets NAV_DLL_ACT 2 (data-link
    # loss -> RTL) with param set-default, so PX4 refuses to arm ("No
    # connection to the GCS"). An env PX4_PARAM_NAV_DLL_ACT=0 does not help:
    # rcS applies it before the airframe, and 0 is the parameter's built-in
    # default, so the airframe's set-default 2 wins. Set it once PX4 is up.
    up=no
    for i in $(seq 1 120); do
        if grep -q "Startup script returned successfully" "$d/px4.log" 2>/dev/null; then up=yes; break; fi
        if gone "${SIM_PGS[1]}"; then return 1; fi
        sleep 0.5
    done
    [[ $up == yes ]] || return 1
    (cd "$d/px4" && "$PX4_BUILD/bin/px4-param" set NAV_DLL_ACT 0) >> "$d/px4_param.log" 2>&1 || return 1
    ( exec setsid env "${genv[@]}" ROS_DOMAIN_ID="$dom" ROS_LOG_DIR="$d/roslog" \
        ros2 run ros_gz_bridge parameter_bridge "${GZ_BRIDGE_TOPICS[@]}" > "$d/bridge.log" 2>&1 ) &
    SIM_PGS+=("$!")
}

bag_counts() {  # bag dir -> JSON object topic -> count (from metadata.yaml)
    python3 - "$1/metadata.yaml" <<'PY'
import json, sys, yaml
try:
    m = yaml.safe_load(open(sys.argv[1]))["rosbag2_bagfile_information"]
    print(json.dumps({t["topic_metadata"]["name"]: t["message_count"]
                      for t in m["topics_with_message_count"]}))
except Exception as e:  # no bag or unreadable: say so in run.json
    print(json.dumps({"unreadable": str(e)[:200]}))
PY
}

RUN_NO=0
run_one() {  # i
    local i=$1 d=$OUT/run$1 dom port agent_pg rec_pg flight_pg status=ok rc=0 t0 t1 deadline
    rm -rf -- "${d:?}"
    mkdir -p "$d/roslog"
    RUN_NO=$((RUN_NO + 1))
    dom=$(( ($$ + RUN_NO) % 100 + 1 ))
    port=$(( 8888 + ($$ + RUN_NO) % 1000 ))
    echo "[run] $i/$RUNS (--sim $SIM, ROS_DOMAIN_ID $dom, uXRCE-DDS port $port)"
    t0=$(date +%s.%N)
    deadline=$(( $(date +%s) + TIMEOUT ))
    ( exec setsid "$XRCE_AGENT" udp4 -p "$port" > "$d/agent.log" 2>&1 ) &
    agent_pg=$!; ACTIVE+=("$agent_pg")
    SIM_PGS=()
    local started=yes
    "start_sim_$SIM" "$d" "$port" "$dom" || started=no
    ACTIVE+=("${SIM_PGS[@]}")
    local topics=("${TOPICS_PX4[@]}")
    [[ $SIM == gz ]] && topics+=("${TOPICS_GZ[@]}")
    ( exec setsid env ROS_DOMAIN_ID="$dom" ROS_LOG_DIR="$d/roslog" ros2 bag record -s mcap \
        -o "$d/bag" "${topics[@]}" > "$d/bag_record.log" 2>&1 ) &
    rec_pg=$!; ACTIVE+=("$rec_pg")
    ( exec setsid env ROS_DOMAIN_ID="$dom" ROS_LOG_DIR="$d/roslog" python3 "$REPO/tools/px4_square_flight.py" \
        --out "$d/flight.json" --side "$SIDE" --alt "$ALT" --timeout "$TIMEOUT" \
        > "$d/flight.log" 2>&1 ) &
    flight_pg=$!; ACTIVE+=("$flight_pg")
    if [[ $started == no ]]; then status=start_failed; echo "  the simulator did not start (see $d)" >&2; fi
    while [[ $status == ok ]] && kill -0 "$flight_pg" 2>/dev/null; do
        if (( $(date +%s) >= deadline )); then status=timeout; break; fi
        local g
        for g in "$agent_pg" "${SIM_PGS[@]}" "$rec_pg"; do
            if gone "$g"; then status=start_failed; echo "  a process ended early (group $g)" >&2; break 2; fi
        done
        sleep 0.5
    done
    if [[ $status != ok ]]; then kill_group "$flight_pg" INT || true; fi
    wait "$flight_pg" || rc=$?
    if [[ $status == ok && $rc -ne 0 ]]; then status=flight_failed; fi
    # the recorder first: it writes the bag's metadata on SIGINT
    kill_group "$rec_pg" INT 20 || true
    local g
    for g in "${SIM_PGS[@]}"; do kill_group "$g" INT || true; done
    kill_group "$agent_pg" INT || true
    kill_active
    t1=$(date +%s.%N)
    local flight='{}'
    [[ -s $d/flight.json ]] && flight=$(cat "$d/flight.json")
    {
        echo "{"
        echo "  \"run\": $i, \"status\": \"$status\", \"flight_rc\": $rc,"
        echo "  \"wall_s\": $(awk -v a="$t0" -v b="$t1" 'BEGIN { printf "%.2f", b - a }'),"
        echo "  \"ros_domain_id\": $dom, \"uxrce_port\": $port,"
        echo "  \"flight\": $flight,"
        echo "  \"bag\": {\"topics\": $(bag_counts "$d/bag")}"
        echo "}"
    } > "$d/run.json"
    echo "  status $status ($(awk -v a="$t0" -v b="$t1" 'BEGIN { printf "%.0f", b - a }') s)"
}

for i in $(seq 1 "$RUNS"); do run_one "$i"; done

# this batch's own programs still running: anything with one of this
# batch's run directories in its arguments (not "<out>/" alone: with --out
# given with a trailing slash that is this script's own command line), or
# PX4 working in one
left=${LEFT[*]:-}
ere_quote() { printf '%s' "$1" | sed 's/[][\.*^$+?(){}|/]/\\&/g'; }
own="$(ere_quote "$OUT")/run[0-9]+/"
for p in $(pgrep -f -- "$own" || true); do
    [[ $p == "$$" ]] && continue
    left+=" $(ps -o args= -p "$p" 2>/dev/null | cut -c1-200)"
done
for p in $(pgrep -f -- "$(ere_quote "$PX4_BUILD")/bin/px4" || true); do
    case $(readlink "/proc/$p/cwd" 2>/dev/null) in "$OUT"/*) left+=" px4 pid $p" ;; esac
done
agentpat="$(ere_quote "$XRCE_AGENT") udp4"
for p in $(pgrep -f -- "$agentpat" || true); do left+=" agent pid $p"; done
if [[ -z $DAEMON_BEFORE ]] && pgrep -f '_ros2_daemon' >/dev/null 2>&1; then left+=" $(pgrep -af '_ros2_daemon' | cut -c1-200)"; fi
[[ -z $left ]] || die "processes left behind:$left"
echo "pgrep: no process left behind"
echo "done: $OUT"
