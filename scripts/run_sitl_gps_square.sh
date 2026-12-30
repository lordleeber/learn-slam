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
#      NAV_LAND, ends when landed and disarmed (flight.json); with --hold,
#      tools/px4_hold_flight.py instead (step-18, see below);
#   5. the recorder gets SIGINT first (it closes the bag), then PX4, then the
#      agent; each group must be gone (rule 8). A run not finished after
#      --timeout s is stopped the same way (status timeout).
# status: ok | flight_failed (the node reported a failure) | timeout |
#   start_failed (a process died before or during the flight) |
#   ev_failed (--ev: tools/slam_to_px4.py ended during the flight).
# run.json: status, the flight's result and phase times, wall time, the
#   bag's message count per topic. Evaluation (GPS error, sensor rates) is
#   done afterwards from the bags (tools/sitl_gps_report.py).
#
# Usage: scripts/run_sitl_gps_square.sh [--sim gz|sih] [--runs N]
#            [--timeout SECONDS] [--out DIR] [--side M] [--alt M]
#            [--world default|arena] [--slam stereo|stereo_inertial]
#            [--ev [--ev-ctrl N] [--ev-fault SPEC]... [--ev-heading-sync DEG]]
#            [--hold S [--gps-off-at T] [--hold-square AT:LEG:STICK]...]
#   defaults: --sim gz --runs 3 --timeout 600 --out out/sitl_gps_square
#             --side 20 --alt 5 --world default
#   --world arena (step-16): sim/worlds/learn_slam_arena.sdf, PX4's default
#             world with textured ground, walls and pillars around the square
#             (sim/models/learn_slam_arena; its textures are written first by
#             tools/make_arena_textures.py if they are missing or differ).
#   --slam MODE (step-16, needs --world arena): ORB-SLAM3 LIVE on the bridged
#             images (and IMU): before the simulator the step-3 node
#             (sim/orbslam3/x500_stereo.yaml) and tools/odom_recorder.py
#             (odometry, left-image arrival times, /clock for the latency in
#             simulated time) start and must be ready; the bag then leaves
#             the two image topics out (camera_info stays: it counts the
#             frames); after the flight, while the bridge still runs,
#             `ros2 topic info -v` of the sensor and odometry topics goes to
#             <run>/slam/qos.txt (G5); once the simulator is stopped the node
#             drains its queue and ends by itself (idle exit, at most
#             --timeout s more), then the recorder; tools/eval_sim_slam.py
#             evaluates against the truth in the bag (frames = what the node
#             and the recorder saw; <run>/slam/run.json,
#             and tools/summarize_sim_slam.py over the batch at the end).
#   --ev (step-17, needs --slam): the live SLAM goes to EKF2 as external
#             vision, GPS kept on: the node publishes its world epoch in
#             frame_id (world_frame_epochs), tools/slam_to_px4.py (started
#             after the node, before the simulator) converts and publishes
#             /fmu/in/vehicle_visual_odometry (<run>/slam/ev_sent.csv,
#             ev_stats.json); PX4 boots with scripts/px4_params_ev.sh --gps on
#             --slam [--ev-ctrl N], each value read back once PX4 is up
#             (<run>/px4_params.json; a wrong reboot parameter is a start
#             failure). --ev-ctrl 0 keeps everything but the fusion: the
#             control batch. Evaluation: tools/sitl_slam_ev_report.py.
#   --hold S (step-18, needs --sim gz: the node runs on Gazebo's /clock):
#             tools/px4_hold_flight.py instead of the square: offboard
#             take-off to --alt, Position mode with centred sticks for S
#             simulated seconds, NAV_LAND (--side is not used).
#   --gps-off-at T (needs --hold and --ev; 0 <= T < S): T s into the hold
#             `param set EKF2_GPS_CTRL 0`, step-5's verified in-flight cut;
#             the SLAM is EKF2's only horizontal aiding from then on.
#             scripts/run_sitl_slam_ev_hold.sh runs this. Evaluation:
#             tools/sitl_slam_hold_report.py.
#   --ev-heading-sync DEG (step-21, needs --ev; default 2): passed to
#             tools/slam_to_px4.py as --heading-sync-deg: once EKF yaw - vision
#             yaw has moved DEG away from what EKF2 captured and is steady, the
#             converter steps reset_counter so EKF2 captures the converged
#             heading (step-17: a 6 deg error kept from the ground). 0 = off.
#             2, not 1: with 1 the moving faults of step-21 (+100 ms) and the
#             slow creep before step-17's square fired syncs on 1.0-1.4 deg
#             changes, each a reset of EKF2's position after the GPS cut;
#             the convergence itself is 4-6 deg.
#   --hold-square AT:LEG:STICK (step-21, needs --hold; repeatable): AT s
#             into the hold, four stick legs of LEG s at |STICK| (forward,
#             right, back, left; 2 s centred between them; tools/
#             px4_hold_mission.py square()): Position mode flies them as a
#             velocity, so the vehicle moves a small square and comes back.
#   --ev-fault SPEC (step-19, needs --ev; repeatable): a fault injected by
#             tools/slam_to_px4.py: dt=MS (timestamp_sample + MS ms),
#             rot=DEG[:x|y|z] (the converter's extrinsic turned by DEG about
#             that body axis, default y), drop=AT:DUR (nothing sent for image
#             stamps in [AT, AT+DUR) simulated s). meta.json lists them.
#   --out must not hold an earlier batch.
# Env: PX4_BUILD, XRCE_AGENT (see scripts/px4_env.sh), PX4_HOME_LAT/LON/ALT
#      (PX4's own defaults if unset)
# Exit: 0 batch finished (a failed run is data, see run.json), 1 missing
#       input or a process left behind, 2 usage error; on SIGINT/SIGTERM it
#       kills the running groups and exits 130/143.
set -euo pipefail

REPO=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
SIM=gz RUNS=3 TIMEOUT=600 OUT=$REPO/out/sitl_gps_square SIDE=20 ALT=5 WORLD=default SLAM= EV=0 EV_CTRL=
HOLD= GPS_OFF= EV_FAULTS=() CONV_FAULT=() SQUARES=() HSYNC=
usage() { sed -n '/^# Usage:/,/^# Env:/p' "$0" >&2; echo "error: $*" >&2; exit 2; }
die() { echo "ERROR: $*" >&2; exit 1; }
need() { [[ $# -ge 2 && -n $2 && $2 != --* ]] || usage "$1 needs a value"; }   # review: "--ev-fault --hold" took --hold
while (($#)); do
    case $1 in
        --sim) need "$@"; SIM=$2; shift 2 ;;
        --runs) need "$@"; RUNS=$2; shift 2 ;;
        --timeout) need "$@"; TIMEOUT=$2; shift 2 ;;
        --out) need "$@"; OUT=$2; shift 2 ;;
        --side) need "$@"; SIDE=$2; shift 2 ;;
        --alt) need "$@"; ALT=$2; shift 2 ;;
        --world) need "$@"; WORLD=$2; shift 2 ;;
        --slam) need "$@"; SLAM=$2; shift 2 ;;
        --ev) EV=1; shift ;;
        --ev-ctrl) need "$@"; EV_CTRL=$2; shift 2 ;;
        --hold) need "$@"; HOLD=$2; shift 2 ;;
        --gps-off-at) need "$@"; GPS_OFF=$2; shift 2 ;;
        --ev-fault) need "$@"; EV_FAULTS+=("$2"); shift 2 ;;
        --hold-square) need "$@"; SQUARES+=("$2"); shift 2 ;;
        --ev-heading-sync) need "$@"; HSYNC=$2; shift 2 ;;
        *) usage "unknown argument '$1'" ;;
    esac
done
case $SIM in gz|sih) ;; *) usage "--sim must be gz or sih" ;; esac
case $WORLD in default|arena) ;; *) usage "--world must be default or arena" ;; esac
[[ $WORLD == default || $SIM == gz ]] || usage "--world arena needs --sim gz"
case $SLAM in ""|stereo|stereo_inertial) ;; *) usage "--slam must be stereo or stereo_inertial" ;; esac
[[ -z $SLAM || $WORLD == arena ]] || usage "--slam needs --world arena (the default world has nothing to track)"
(( ! EV )) || [[ -n $SLAM ]] || usage "--ev needs --slam (it sends the live SLAM to EKF2)"
[[ -z $EV_CTRL ]] || (( EV )) || usage "--ev-ctrl needs --ev"
[[ -z $EV_CTRL ]] || { [[ $EV_CTRL =~ ^[0-9]+$ ]] && (( 10#$EV_CTRL <= 15 )); } || usage "--ev-ctrl must be 0-15"
[[ -z $EV_CTRL ]] || EV_CTRL=$((10#$EV_CTRL))   # review: "03" would be no JSON number in meta.json
num='^([1-9][0-9]*|0)(\.[0-9]+)?$'
if [[ -n $HOLD ]]; then
    { [[ $HOLD =~ $num ]] && awk -v h="$HOLD" 'BEGIN { exit !(h > 0) }'; } || usage "--hold must be a positive number (s)"
    [[ $SIM == gz ]] || usage "--hold needs --sim gz (the hold node runs on Gazebo's /clock)"
fi
if [[ -n $GPS_OFF ]]; then
    [[ -n $HOLD ]] || usage "--gps-off-at needs --hold"
    (( EV )) || usage "--gps-off-at needs --ev (without the SLAM, EKF2 would have no horizontal aiding)"
    { [[ $GPS_OFF =~ $num ]] && awk -v e="$GPS_OFF" -v h="$HOLD" 'BEGIN { exit !(e < h) }'; } \
        || usage "--gps-off-at must be a number of seconds below --hold"
fi
sdec='^-?([1-9][0-9]*|0)(\.[0-9]+)?$'
if [[ -n $HSYNC ]]; then
    (( EV )) || usage "--ev-heading-sync needs --ev"
    [[ $HSYNC =~ $num ]] || usage "--ev-heading-sync must be a number of degrees >= 0"
fi
HSYNC=${HSYNC:-2}
SQ_SPANS=()
for q in "${SQUARES[@]}"; do
    [[ -n $HOLD ]] || usage "--hold-square needs --hold"
    IFS=: read -r qa ql qs qx <<< "$q"
    { [[ -z ${qx-} && $qa =~ $num && $ql =~ $num && $qs =~ $sdec ]] \
        && awk -v l="$ql" -v s="$qs" 'BEGIN { exit !(l > 0 && s >= -1 && s <= 1 && s != 0) }'; } \
        || usage "--hold-square must be AT:LEG:STICK (AT >= 0 s, LEG > 0 s, 0 < |STICK| <= 1)"
    awk -v a="$qa" -v l="$ql" -v h="$HOLD" 'BEGIN { exit !(a + 4 * l + 6 <= h) }' \
        || usage "--hold-square $q ends after the hold ($HOLD s): a square takes AT + 4 LEG + 6 s"
    for p in "${SQ_SPANS[@]}"; do   # review: overlapping squares failed only once the sim was up
        awk -v a="$qa" -v e="$(awk -v a="$qa" -v l="$ql" 'BEGIN { print a + 4 * l + 6 }')" -v s="$p" \
            'BEGIN { split(s, b, ":"); exit !(e <= b[1] || a >= b[2]) }' \
            || usage "--hold-square $q overlaps another square (each takes [AT, AT + 4 LEG + 6) s)"
    done
    SQ_SPANS+=("$qa:$(awk -v a="$qa" -v l="$ql" 'BEGIN { print a + 4 * l + 6 }')")
done
for f in "${EV_FAULTS[@]}"; do
    (( EV )) || usage "--ev-fault needs --ev (the fault is injected by tools/slam_to_px4.py)"
    case $f in
        dt=*) [[ ${f#dt=} =~ $sdec ]] || usage "--ev-fault dt=MS: MS must be a number"
              CONV_FAULT+=(--fault-dt-ms "${f#dt=}") ;;
        rot=*) v=${f#rot=} ax=y
               if [[ $v == *:* ]]; then ax=${v#*:} v=${v%%:*}; fi
               { [[ $v =~ $sdec ]] && [[ $ax == [xyz] ]]; } || usage "--ev-fault rot=DEG[:x|y|z]"
               CONV_FAULT+=(--fault-rot-deg "$v" --fault-rot-axis "$ax") ;;
        drop=*) v=${f#drop=}
                { [[ $v == *:* && ${v%%:*} =~ $num && ${v#*:} =~ $num ]] \
                  && awk -v d="${v#*:}" 'BEGIN { exit !(d > 0) }'; } || usage "--ev-fault drop=AT:DUR (AT >= 0, DUR > 0 s)"
                CONV_FAULT+=(--fault-drop "$v") ;;
        *) usage "--ev-fault must be dt=MS, rot=DEG[:x|y|z] or drop=AT:DUR" ;;
    esac
done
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
# process groups, bag counts, Gazebo and PX4 start-up, leftover check
# shellcheck source=sitl_common.sh
source "$REPO/scripts/sitl_common.sh"
if [[ $SIM == gz ]]; then
    command -v gz >/dev/null 2>&1 || die "Gazebo Harmonic (gz) is not installed (scripts/px4-gz.apt); --sim gz needs it"
    [[ -e $PX4_BUILD/bin/px4-gz_bridge ]] || die "PX4 was built without the Gazebo bridge; run scripts/build_px4_sitl.sh --require-gz"
    [[ -f $PX4_BUILD/etc/init.d-posix/airframes/4090_gz_x500_stereo ]] \
        || die "PX4 lacks airframe 4090_gz_x500_stereo (patches/px4/0001); run scripts/setup_third_party.sh px4, then scripts/build_px4_sitl.sh --require-gz"
    ros2 pkg prefix ros_gz_bridge >/dev/null 2>&1 || die "ros_gz_bridge not found; run scripts/build_ros_gz.sh"
    gz_load_env
    if [[ $WORLD == arena ]]; then
        TEX=$REPO/sim/models/learn_slam_arena/materials/textures
        EPY=${LEARN_SLAM_EVAL_PYTHON:-$REPO/.venv/bin/python}
        if ! "$EPY" "$REPO/tools/make_arena_textures.py" --out "$TEX" --check; then
            "$EPY" "$REPO/tools/make_arena_textures.py" --out "$TEX" > /dev/null || die "could not write the arena textures"
        fi
    fi
fi
if [[ -n $SLAM ]]; then
    ORB=${ORBSLAM3_DIR:-$REPO/third_party/src/orbslam3}
    NODE=${SLAM_NODE:-$REPO/build/ros2/learn_slam_orbslam3/orbslam3_node}
    EPY=${LEARN_SLAM_EVAL_PYTHON:-$REPO/.venv/bin/python}
    [[ -x $NODE ]] || die "no SLAM node at $NODE; run scripts/build_ros2_pkgs.sh"
    [[ -s $ORB/Vocabulary/ORBvoc.txt ]] || die "no ORB-SLAM3 vocabulary under $ORB"
    [[ -x $EPY ]] || die "no Python for the evaluation at $EPY"
fi
PARAMS=() PARAM_ENV=()
REBOOT_PARAMS=" EKF2_HGT_REF EKF2_EV_DELAY EKF2_GPS_DELAY UXRCE_DDS_SYNCT SDLOG_PROFILE "
if (( EV )); then
    mapfile -t PARAMS < <("$REPO/scripts/px4_params_ev.sh" --gps on --slam ${EV_CTRL:+--ev-ctrl "$EV_CTRL"})
    (( ${#PARAMS[@]} )) || die "scripts/px4_params_ev.sh gave no parameters"
    for kv in "${PARAMS[@]}"; do PARAM_ENV+=("PX4_PARAM_$kv"); done
fi
# the Gazebo world's origin (default.sdf's spherical_coordinates), given to
# PX4 too (px4-rc.gzsim sets it in Gazebo), so the truth's origin is known
HOME_LAT=${PX4_HOME_LAT:-47.397971057728974}
HOME_LON=${PX4_HOME_LON:-8.546163739800146}
HOME_ALT=${PX4_HOME_ALT:-0}
DAEMON_BEFORE=$(pgrep -f '_ros2_daemon' || true)

install_traps

mkdir -p "$OUT"
OUT=$(cd "$OUT" && pwd)
{
    echo "{"
    echo "  \"date_utc\": \"$(date -u +%Y-%m-%dT%H:%M:%SZ)\", \"sim\": \"$SIM\", \"runs\": $RUNS,"
    echo "  \"timeout_s\": $TIMEOUT, \"side_m\": $SIDE, \"alt_m\": $ALT, \"nproc\": $(nproc), \"world\": \"$WORLD\", \"slam\": \"$SLAM\","
    echo "  \"ev\": $( ((EV)) && echo true || echo false ), \"ev_ctrl\": ${EV_CTRL:-null}, \"ev_heading_sync_deg\": $( ((EV)) && echo "$HSYNC" || echo null ),"
    echo "  \"flight\": \"$([[ -n $HOLD ]] && echo hold || echo square)\", \"hold_s\": ${HOLD:-null}, \"gps_off_at_s\": ${GPS_OFF:-null},"
    printf '  "ev_faults": ['; sep=; for f in "${EV_FAULTS[@]}"; do printf '%s"%s"' "$sep" "$f"; sep=", "; done; echo '],'
    printf '  "hold_squares": ['; sep=; for q in "${SQUARES[@]}"; do printf '%s"%s"' "$sep" "$q"; sep=", "; done; echo '],'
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
    track "$!"
}

# Gazebo (sitl_common.sh): the world with --headless-rendering for the
# cameras, then PX4 with airframe 4090_gz_x500_stereo (patches/px4/0001),
# which spawns sim/models/x500_stereo.
GZ_WORLD=default GZ_WORLD_FILE=default
if [[ $WORLD == arena ]]; then GZ_WORLD=learn_slam_arena GZ_WORLD_FILE=$REPO/sim/worlds/learn_slam_arena.sdf; fi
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
start_sim_gz() {  # dir port dom -> sets SIM_PGS; returns 1 if the world or PX4 never came up
    local d=$1 port=$2 dom=$3
    gz_genv "learnslam_$$_$RUN_NO"
    start_gz_world "$d" "$GZ_WORLD_FILE" || return 1
    start_px4 "$d" "$port" "$dom" PX4_GZ_STANDALONE=1 PX4_GZ_WORLD="$GZ_WORLD" PX4_SYS_AUTOSTART=4090 \
        PX4_HOME_LAT="$HOME_LAT" PX4_HOME_LON="$HOME_LON" PX4_HOME_ALT="$HOME_ALT" "${PARAM_ENV[@]}" || return 1
    # No ground station here: x500's airframe sets NAV_DLL_ACT 2 (data-link
    # loss -> RTL) with param set-default, so PX4 refuses to arm ("No
    # connection to the GCS"). An env PX4_PARAM_NAV_DLL_ACT=0 does not help:
    # rcS applies it before the airframe, and 0 is the parameter's built-in
    # default, so the airframe's set-default 2 wins. Set it once PX4 is up.
    px4_cmd "$d" param set NAV_DLL_ACT 0 >> "$d/px4_param.log" 2>&1 || return 1
    if (( EV )); then
        read_back "$d" || { echo "  a parameter that needs a reboot is wrong (see $d/px4_param.log)" >&2; return 1; }
    fi
    ( exec setsid env "${GENV[@]}" ROS_DOMAIN_ID="$dom" ROS_LOG_DIR="$d/roslog" \
        ros2 run ros_gz_bridge parameter_bridge "${GZ_BRIDGE_TOPICS[@]}" > "$d/bridge.log" 2>&1 ) &
    track "$!"
}

# ---- live SLAM (--slam, step-16) ----
SLAM_TOPICS=(/stereo/left/image_raw /stereo/right/image_raw /stereo/imu /learn_slam/orbslam3/odom)
SLAM_REF=imu
[[ $SLAM == stereo ]] && SLAM_REF=cam0
start_slam() {  # dir dom -> sets node_pg, srec_pg (in ACTIVE); 1 if either never got ready
    local d=$1 dom=$2 s=$1/slam i
    mkdir -p "$s"
    ( exec setsid env ROS_DOMAIN_ID="$dom" ROS_LOG_DIR="$d/roslog" "$NODE" --ros-args \
        -p mode:="$SLAM" -p vocabulary:="$ORB/Vocabulary/ORBvoc.txt" \
        -p settings:="$REPO/sim/orbslam3/x500_stereo.yaml" -p out_dir:="$s" \
        -p stats_file:="$s/node_stats.json" -p ready_file:="$s/node.ready" -p idle_exit_s:=5.0 \
        -p cam0_topic:=/stereo/left/image_raw -p cam1_topic:=/stereo/right/image_raw \
        -p imu_topic:=/stereo/imu -p world_frame_epochs:=$( ((EV)) && echo true || echo false ) \
        > "$s/node.log" 2>&1 ) &
    node_pg=$!; ACTIVE+=("$node_pg")
    ( exec setsid env ROS_DOMAIN_ID="$dom" ROS_LOG_DIR="$d/roslog" python3 "$REPO/tools/odom_recorder.py" \
        --topic /learn_slam/orbslam3/odom --csv "$s/odom.csv" --images-topic /stereo/left/image_raw \
        --images-csv "$s/images.csv" --clock-topic /clock --stats "$s/recorder_stats.json" \
        --ready-file "$s/recorder.ready" > "$s/recorder.log" 2>&1 ) &
    srec_pg=$!; ACTIVE+=("$srec_pg")
    if (( EV )); then
        ( exec setsid env ROS_DOMAIN_ID="$dom" ROS_LOG_DIR="$d/roslog" python3 "$REPO/tools/slam_to_px4.py" \
            --mode "$SLAM" --csv "$s/ev_sent.csv" --stats "$s/ev_stats.json" --ready-file "$s/ev.ready" \
            "${CONV_FAULT[@]}" --heading-sync-deg "$HSYNC" \
            > "$s/ev.log" 2>&1 ) &
        conv_pg=$!; ACTIVE+=("$conv_pg")
    fi
    for i in $(seq 1 240); do
        if [[ -e $s/node.ready && -e $s/recorder.ready ]] && { (( ! EV )) || [[ -e $s/ev.ready ]]; }; then return 0; fi
        dead "$node_pg" && return 1
        dead "$srec_pg" && return 1
        if (( EV )) && dead "$conv_pg"; then return 1; fi
        sleep 0.5
    done
    return 1
}
finish_slam() {  # dir started(yes|no): the node drains its queue and exits by itself (at most --timeout s), then the recorder
    local d=$1 started=$2 i deadline
    # review: its own deadline from now, not what is left of the flight's
    deadline=$(( $(date +%s) + TIMEOUT ))
    # a simulator that never came up sent nothing: the node, idle since its
    # start, has no last message to time its exit from (step-17: it waited
    # the whole --timeout). Only then: a process that died mid-flight is also
    # start_failed, but the node has a queue to drain (review)
    [[ $started == yes ]] || deadline=$(( $(date +%s) + 10 ))
    while kill -0 "$node_pg" 2>/dev/null && (( $(date +%s) < deadline )); do sleep 0.5; done
    if kill -0 "$node_pg" 2>/dev/null; then
        echo "  the SLAM node had not ended by itself: SIGINT" >&2
        echo timeout > "$d/slam/node_stopped"
        kill_group "$node_pg" INT 60 || true
    fi
    local nrc=0
    wait "$node_pg" || nrc=$?
    echo "$nrc" > "$d/slam/node_exit_code"
    sleep 1
    kill_group "$srec_pg" INT || true
    if [[ -n $conv_pg ]]; then kill_group "$conv_pg" INT || true; fi
}
evaluate_slam() {  # dir i flight_status
    local d=$1 i=$2 fst=$3 s=$1/slam
    [[ -d $s ]] || return 0
    "$EPY" "$REPO/tools/sim_truth.py" --bag "$d/bag" --out "$s/gt_$SLAM_REF.tum" --frame "$SLAM_REF" \
        > "$s/truth.log" 2>&1 || true
    # frames: what the node and the recorder saw (both start before the
    # simulator); the bag starts after it and misses the first frames
    if [[ -s $s/gt_$SLAM_REF.tum ]]; then
        "$EPY" "$REPO/tools/eval_sim_slam.py" --run "$s" --truth "$s/gt_$SLAM_REF.tum" --frames auto \
            > "$s/eval.log" 2>&1 || true
    fi
    "$EPY" - "$s" "$i" "$fst" "$SLAM" <<'PY'
import json, sys
from pathlib import Path
s, i, fst, mode = sys.argv[1:]
s = Path(s)
ev = None
try:
    ev = json.loads((s / "eval.json").read_text())
except (OSError, ValueError):
    pass
rc = (s / "node_exit_code").read_text().strip() if (s / "node_exit_code").is_file() else "none"
if fst != "ok":
    status = "flight_" + fst
elif not (s / "node.ready").exists():
    status = "node_failed"
elif (s / "node_stopped").exists():
    status = "timeout" if (s / "node_stopped").read_text().strip() == "timeout" else "node_failed"
elif rc != "0":
    status = "node_failed"
elif ev is None:
    status = "eval_failed"
elif ev["subscriber"].get("received", 0) == 0:
    status = "no_odometry"
else:
    status = "ok"
json.dump({"source": "live", "mode": mode, "run": int(i), "status": status, "node_exit_code": rc,
           "eval": ev}, open(s / "run.json", "w"), indent=2)
fin = (ev or {}).get("final") or {}
print(f"  SLAM {mode}: {status}" + (f", final ATE {fin['ate_rmse_m']:.3f} m" if "ate_rmse_m" in fin else ""))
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
    local started=yes node_pg="" srec_pg="" conv_pg=""
    # live SLAM first: the node takes seconds to load its vocabulary, and a
    # frame bridged before it subscribes is never seen (step-16: 31 frames)
    if [[ -n $SLAM ]] && ! start_slam "$d" "$dom"; then
        started=no
        echo "  the SLAM node or its recorder did not start (see $d/slam)" >&2
        # review: stop both now; the node would never get data to idle-exit on
        kill_group "$node_pg" INT 20 || true
        kill_group "$srec_pg" INT || true
        [[ -z $conv_pg ]] || kill_group "$conv_pg" INT || true
        echo start_failed > "$d/slam/node_stopped"
        node_pg="" srec_pg="" conv_pg=""
    fi
    if [[ $started == yes ]]; then "start_sim_$SIM" "$d" "$port" "$dom" || started=no; fi
    # start_gz_world / start_px4 / track put each group in ACTIVE as it starts
    local topics=("${TOPICS_PX4[@]}") t
    if [[ $SIM == gz ]]; then
        for t in "${TOPICS_GZ[@]}"; do
            # live SLAM: the images go to the node, not into the bag
            [[ -n $SLAM && $t == */image_raw ]] || topics+=("$t")
        done
    fi
    (( ! EV )) || topics+=(/fmu/in/vehicle_visual_odometry)

    ( exec setsid env ROS_DOMAIN_ID="$dom" ROS_LOG_DIR="$d/roslog" ros2 bag record -s mcap \
        -o "$d/bag" "${topics[@]}" > "$d/bag_record.log" 2>&1 ) &
    rec_pg=$!; ACTIVE+=("$rec_pg")
    local fly=("$REPO/tools/px4_square_flight.py" --out "$d/flight.json" --side "$SIDE" --alt "$ALT"
               --timeout "$TIMEOUT")
    if [[ -n $HOLD ]]; then
        fly=("$REPO/tools/px4_hold_flight.py" --out "$d/flight.json" --alt "$ALT" --hold "$HOLD"
             --timeout "$TIMEOUT" --px4-bin "$PX4_BUILD/bin" --px4-cwd "$d/px4")
        [[ -z $GPS_OFF ]] || fly+=(--event "$GPS_OFF:param set EKF2_GPS_CTRL 0")
        for q in "${SQUARES[@]}"; do fly+=(--square "$q"); done
    fi
    ( exec setsid env ROS_DOMAIN_ID="$dom" ROS_LOG_DIR="$d/roslog" python3 "${fly[@]}" \
        > "$d/flight.log" 2>&1 ) &
    flight_pg=$!; ACTIVE+=("$flight_pg")
    if [[ $started == no ]]; then status=start_failed; echo "  the simulator did not start (see $d)" >&2; fi
    while [[ $status == ok ]] && kill -0 "$flight_pg" 2>/dev/null; do
        if (( $(date +%s) >= deadline )); then status=timeout; break; fi
        local g
        for g in "$agent_pg" "${SIM_PGS[@]}" "$rec_pg"; do
            if dead "$g"; then status=start_failed; echo "  a process ended early (group $g)" >&2; break 2; fi
        done
        # review: EKF2 must not lose its vision silently mid-flight
        if [[ -n $conv_pg ]] && dead "$conv_pg"; then status=ev_failed; echo "  tools/slam_to_px4.py ended during the flight (see $d/slam/ev.log)" >&2; break; fi
        sleep 0.5
    done
    if [[ $status != ok ]]; then kill_group "$flight_pg" INT || true; fi
    wait "$flight_pg" || rc=$?
    if [[ $status == ok && $rc -ne 0 ]]; then status=flight_failed; fi
    if [[ -n $node_pg ]]; then  # G5 evidence while every publisher is still up
        local tp
        for tp in "${SLAM_TOPICS[@]}"; do
            echo "== $tp"
            env ROS_DOMAIN_ID="$dom" ROS_LOG_DIR="$d/roslog" timeout 30 ros2 topic info -v --no-daemon "$tp" 2>&1 || true
        done > "$d/slam/qos.txt"
    fi
    # the recorder first: it writes the bag's metadata on SIGINT
    kill_group "$rec_pg" INT 20 || true
    local g
    for g in "${SIM_PGS[@]}"; do kill_group "$g" INT || true; done
    kill_group "$agent_pg" INT || true
    if [[ -n $node_pg ]]; then finish_slam "$d" "$started"; fi
    kill_active
    t1=$(date +%s.%N)
    local flight='{}'
    [[ -s $d/flight.json ]] && flight=$(cat "$d/flight.json")
    {
        echo "{"
        echo "  \"run\": $i, \"status\": \"$status\", \"flight_rc\": $rc,"
        echo "  \"wall_s\": $(awk -v a="$t0" -v b="$t1" 'BEGIN { printf "%.2f", b - a }'),"
        echo "  \"ros_domain_id\": $dom, \"uxrce_port\": $port,"
        echo "  \"gz_start_attempts\": $(cat "$d/gz_start_attempts" 2>/dev/null || echo null),"
        echo "  \"flight\": $flight,"
        echo "  \"bag\": {\"topics\": $(bag_counts "$d/bag")}"
        echo "}"
    } > "$d/run.json"
    echo "  status $status ($(awk -v a="$t0" -v b="$t1" 'BEGIN { printf "%.0f", b - a }') s)"
    if [[ -n $SLAM ]]; then evaluate_slam "$d" "$i" "$status"; fi
}

for i in $(seq 1 "$RUNS"); do run_one "$i"; done
if [[ -n $SLAM ]]; then
    "$EPY" "$REPO/tools/summarize_sim_slam.py" --batch "$OUT" --glob 'run*/slam/run.json' --kind live > /dev/null \
        || echo "WARNING: the SLAM summary failed" >&2
fi

check_leftovers || exit 1
echo "done: $OUT"
