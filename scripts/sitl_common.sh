# sitl_common.sh — shared parts of the SITL run scripts (step-4 and later).
# Sourced, not run. The caller sets REPO, OUT, PX4_BUILD, XRCE_AGENT and
# DAEMON_BEFORE (pgrep of the ROS 2 daemon before the batch started).
#
# Process groups (rule 8): every program runs in its own group (setsid);
# ACTIVE holds the groups still to stop, LEFT the ones that would not go.

ACTIVE=()
LEFT=()
gone() { ! kill -0 -- "-$1" 2>/dev/null; }
# dead: neither the group nor its first process is there. Right after
# `( exec setsid prog ) &` the group may not exist yet (setsid has not run)
# while the process does: "gone" alone would call a healthy start dead.
dead() { gone "$1" && ! kill -0 "$1" 2>/dev/null; }
# track: a group just started belongs to this run (SIM_PGS) and is stopped on
# a signal (ACTIVE) from that moment, also while start-up is still waiting
track() { SIM_PGS+=("$1"); ACTIVE+=("$1"); }
kill_group() {  # pgid [signal [grace_s]]: signal (TERM), grace (10 s), KILL; 0 once empty
    local g=$1 sig=${2:-TERM} grace=${3:-10} i
    # `( exec setsid ... ) &` makes the group only once setsid has run: a
    # group asked to stop right after it was started may not exist yet while
    # its process does (2026-12-26: a run whose world crashed at once left
    # the flight node running and the script waiting on it). Give setsid a
    # moment; if the group still is not there, signal the process.
    for i in $(seq 1 25); do
        gone "$g" || break
        kill -0 "$g" 2>/dev/null || return 0
        sleep 0.2
    done
    if gone "$g"; then
        kill "-$sig" "$g" 2>/dev/null || return 0
        for i in $(seq 1 $((grace * 5))); do kill -0 "$g" 2>/dev/null || return 0; sleep 0.2; done
        kill -KILL "$g" 2>/dev/null || return 0
        for i in $(seq 1 25); do kill -0 "$g" 2>/dev/null || return 0; sleep 0.2; done
        return 1
    fi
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
install_traps() {
    trap 'on_signal 130' INT
    trap 'on_signal 143' TERM
    trap 'kill_active' EXIT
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

# Gazebo: PX4's own gz environment (build/.../rootfs/gz_env.sh: worlds,
# PX4's models and plugins), with the repo's sim/models first.
gz_load_env() {
    # PX4's gz_env.sh appends to variables that may be unset (set -u)
    GZ_SIM_RESOURCE_PATH=${GZ_SIM_RESOURCE_PATH:-} GZ_SIM_SYSTEM_PLUGIN_PATH=${GZ_SIM_SYSTEM_PLUGIN_PATH:-}
    # shellcheck disable=SC1091
    source "$PX4_BUILD/rootfs/gz_env.sh"
}
# GZ_PARTITION keeps each run's gz-transport topics apart; GZ_IP=127.0.0.1
# keeps them on this machine.
# PX4_GZ_MODELS is where px4-rc.gzsim takes the spawned model's model.sdf
# from (file://${PX4_GZ_MODELS}/<model>/model.sdf): the repo's sim/models for
# x500_stereo (step-4), PX4's own for x500_vision (step-5).
gz_genv() {  # partition [models dir, default the repo's sim/models] -> sets GENV
    GENV=(GZ_IP=127.0.0.1 GZ_PARTITION="$1"
        PX4_GZ_MODELS="${2:-$REPO/sim/models}" GZ_SIM_RESOURCE_PATH="$REPO/sim/models:$PX4_GZ_MODELS:$PX4_GZ_WORLDS"
        GZ_SIM_SYSTEM_PLUGIN_PATH="$PX4_GZ_PLUGINS" GZ_SIM_SERVER_CONFIG_PATH="$PX4_GZ_SERVER_CONFIG")
}
# The world is started here, not by PX4 (PX4_GZ_STANDALONE=1): cameras
# without a display need `--headless-rendering` (EGL), which PX4's
# px4-rc.gzsim does not pass.
# Gazebo Harmonic (gz-sim 8.16.0) sometimes dies in its first second:
# a segmentation fault in getenv() inside gz-transport's discovery thread
# (seen once in 9 starts on 2026-12-26, before PX4 was started). A world that
# dies before its clock topic appears is started again, up to 3 tries in
# all; the count goes to <run>/gz_start_attempts. A world that dies later is
# a failed run as before.
# world: a name in PX4's worlds directory (default) or a path to an .sdf file
# (the repo's sim/worlds, step-16); the world's name must be the file's stem.
start_gz_world() {  # dir world [rendering yes|no] -> appends the group to SIM_PGS (and ACTIVE); 1 if it never came up
    local d=$1 world=$2 rendering=${3:-yes} i up=no topics try g file
    if [[ $world == */* ]]; then file=$world; world=$(basename "$world" .sdf); else file=$PX4_GZ_WORLDS/$world.sdf; fi
    local -a flags=(-s -r -v 2)
    [[ $rendering == yes ]] && flags+=(--headless-rendering)
    for try in 1 2 3; do
        echo "$try" > "$d/gz_start_attempts"
        ( exec setsid env "${GENV[@]}" gz sim "${flags[@]}" "$file" \
            > "$d/gz.log" 2>&1 ) &
        g=$!
        ACTIVE+=("$g")
        # read the whole list first: `gz topic -l | grep -q` under pipefail
        # can fail with SIGPIPE although the topic is there
        for i in $(seq 1 120); do
            topics=$(env "${GENV[@]}" gz topic -l 2>/dev/null || true)
            if grep -q "^/world/$world/clock" <<< "$topics"; then up=yes; break 2; fi
            if dead "$g"; then break; fi
            sleep 0.5
        done
        kill_group "$g" INT || true
        [[ -s $d/gz.log ]] && mv "$d/gz.log" "$d/gz.try$try.log"
        (( i < 120 )) || break      # it never came up but did not die: no retry
    done
    SIM_PGS+=("$g")
    [[ $up == yes ]]
}
start_px4() {  # dir port dom NAME=VALUE... -> appends the group to SIM_PGS (and ACTIVE); 1 if it never started
    local d=$1 port=$2 dom=$3 i up=no
    shift 3
    mkdir -p "$d/px4"
    ( cd "$d/px4" && exec setsid env "${GENV[@]}" ROS_DOMAIN_ID="$dom" PX4_UXRCE_DDS_PORT="$port" \
        HEADLESS=1 "$@" "$PX4_BUILD/bin/px4" "$PX4_BUILD/etc" -s etc/init.d-posix/rcS -d \
        > "$d/px4.log" 2>&1 ) &
    local g=$!
    track "$g"
    for i in $(seq 1 120); do
        if grep -q "Startup script returned successfully" "$d/px4.log" 2>/dev/null; then up=yes; break; fi
        if dead "$g"; then return 1; fi
        sleep 0.5
    done
    [[ $up == yes ]]
}
px4_cmd() {  # dir command args... : PX4's shell client in that run's PX4 directory
    local d=$1 c=$2
    shift 2
    (cd "$d/px4" && "$PX4_BUILD/bin/px4-$c" "$@")
}

# PX4 parameters given as PX4_PARAM_<NAME> at boot (rcS sets them before the
# airframe), checked once PX4 is up. Globals: PARAMS (NAME=VALUE lines) and
# REBOOT_PARAMS (" NAME NAME "): a wrong one of those cannot be fixed now.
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

# this batch's own programs still running: anything with one of this
# batch's run directories in its arguments (not "<out>/" alone: with --out
# given with a trailing slash that is the script's own command line), PX4
# working in one, any MicroXRCEAgent, and a ROS 2 daemon this batch started.
check_leftovers() {
    local left=${LEFT[*]:-} p own agentpat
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
    if [[ -z $DAEMON_BEFORE ]] && pgrep -f '_ros2_daemon' >/dev/null 2>&1; then
        left+=" $(pgrep -af '_ros2_daemon' | cut -c1-200)"
    fi
    [[ -z $left ]] || { echo "ERROR: processes left behind:$left" >&2; return 1; }
    echo "pgrep: no process left behind"
}
