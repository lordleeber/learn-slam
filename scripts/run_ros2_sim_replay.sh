#!/usr/bin/env bash
# run_ros2_sim_replay.sh — Gazebo bags through ROS 2 Jazzy: ros2 bag play ->
# ORB-SLAM3 node -> an INDEPENDENT recorder; N runs per (bag, mode), every
# run measured at the recorder and evaluated against the Gazebo truth
# (ROADMAP step-16, the offline half).
#
# The bags come from scripts/run_sitl_gps_square.sh --world arena (the
# step-4 square in the textured world). Per run (<out>/<source>/<mode>/run<i>/),
# each process in its own process group and ROS_DOMAIN_ID:
#   1. the node (build/ros2/learn_slam_orbslam3/orbslam3_node, step-3) with
#      sim/orbslam3/x500_stereo.yaml, on /stereo/left/image_raw,
#      /stereo/right/image_raw and /stereo/imu; idle exit after --idle-exit s,
#      so it ends by itself after the bag, once every queued frame is done;
#   2. tools/odom_recorder.py on the node's odometry (RELIABLE/VOLATILE, the
#      node's offer, G5) and the left image (arrival times, for the latency);
#   3. once both are ready: ros2 bag play of only the three sensor topics,
#      after a 3 s delay so discovery has matched everybody;
#   4. wait for the node; a run not over after --timeout s is stopped
#      (timeout); then SIGINT the recorder and check each group is gone;
#   5. tools/eval_sim_slam.py against the truth from the same bag
#      (tools/sim_truth.py: cam0 for stereo, imu for stereo_inertial).
# At the end tools/summarize_sim_slam.py writes summary.json / summary.md.
# <source> is the name of the bag's parent directory (run1, run2, ...).
# status: ok | no_odometry | node_failed | timeout | eval_failed.
#
# Usage: scripts/run_ros2_sim_replay.sh --bags "BAG_DIR ..." [--runs N]
#            [--modes "stereo stereo_inertial"] [--timeout SECONDS]
#            [--out DIR] [--node PATH] [--idle-exit SECONDS]
#   defaults: --runs 5 --modes "stereo stereo_inertial" --timeout 900
#             --out out/ros2_sim_replay --idle-exit 5
#   --out must not hold an earlier batch. --idle-exit 0 turns the node's idle
#   exit off (each run then ends only by --timeout), as in run_ros2_euroc.sh.
# Env: ORBSLAM3_DIR (default third_party/src/orbslam3),
#      LEARN_SLAM_EVAL_PYTHON (default .venv/bin/python)
# Exit: 0 batch finished (failed runs are data), 1 missing input or a
#       process left behind, 2 usage error; 130/143 on SIGINT/SIGTERM.
set -euo pipefail

REPO=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
ORB=${ORBSLAM3_DIR:-$REPO/third_party/src/orbslam3}
PY=${LEARN_SLAM_EVAL_PYTHON:-$REPO/.venv/bin/python}
SETTINGS=$REPO/sim/orbslam3/x500_stereo.yaml
BAGS="" RUNS=5 MODES="stereo stereo_inertial" TIMEOUT=900 OUT=$REPO/out/ros2_sim_replay
NODE=$REPO/build/ros2/learn_slam_orbslam3/orbslam3_node IDLE=5
ODOM_TOPIC=/learn_slam/orbslam3/odom
CAM0=/stereo/left/image_raw CAM1=/stereo/right/image_raw IMU=/stereo/imu

usage() { sed -n '/^# Usage:/,/^# Env:/p' "$0" >&2; echo "error: $*" >&2; exit 2; }
die() { echo "ERROR: $*" >&2; exit 1; }
need() { [[ $# -ge 2 && -n $2 ]] || usage "$1 needs a value"; }
while (($#)); do
    case $1 in
        --bags) need "$@"; BAGS=$2; shift 2 ;;
        --runs) need "$@"; RUNS=$2; shift 2 ;;
        --modes) need "$@"; MODES=$2; shift 2 ;;
        --timeout) need "$@"; TIMEOUT=$2; shift 2 ;;
        --out) need "$@"; OUT=$2; shift 2 ;;
        --node) need "$@"; NODE=$2; shift 2 ;;
        --idle-exit) need "$@"; IDLE=$2; shift 2 ;;
        *) usage "unknown argument '$1'" ;;
    esac
done
[[ -n $BAGS ]] || usage "--bags is required"
[[ $RUNS =~ ^[1-9][0-9]*$ ]] || usage "--runs must be a positive integer"
[[ $TIMEOUT =~ ^[1-9][0-9]*$ ]] || usage "--timeout must be a positive integer (s)"
[[ $IDLE =~ ^[0-9]+$ ]] || usage "--idle-exit must be a whole number of seconds"
declare -A REF=([stereo]=cam0 [stereo_inertial]=imu)
for m in $MODES; do [[ -n ${REF[$m]:-} ]] || usage "unknown mode '$m' (stereo, stereo_inertial)"; done
declare -A SRC=()
for b in $BAGS; do
    [[ -f $b/metadata.yaml ]] || die "$b is not a ROS 2 bag (no metadata.yaml)"
    s=$(basename "$(cd "$b/.." && pwd)")
    [[ $s =~ ^[A-Za-z0-9_.-]+$ ]] || die "bag $b: its parent directory name '$s' is not a plain name"
    [[ -z ${SRC[$s]:-} ]] || die "two bags in directories named '$s'"
    SRC[$s]=$(cd "$b" && pwd)
done
[[ -x $NODE ]] || die "no node at $NODE; run scripts/build_ros2_pkgs.sh"
[[ -s $ORB/Vocabulary/ORBvoc.txt ]] || die "no ORB-SLAM3 vocabulary under $ORB; run scripts/setup_third_party.sh orbslam3"
[[ -x $PY ]] || die "no Python for the evaluation at $PY; run scripts/setup_third_party.sh evo"
source "$REPO/scripts/ros2_env.sh"
if ldd "$NODE" | grep -q 'not found'; then die "$NODE cannot load its libraries"; fi
if [[ -d $OUT ]] && [[ -n $(find "$OUT" -mindepth 4 -maxdepth 4 -name run.json -print -quit) ]]; then
    die "$OUT already holds an earlier batch; give a new --out"
fi
DAEMON_BEFORE=$(pgrep -f '_ros2_daemon' || true)
# process groups and kill helpers (gone, kill_group, kill_active, traps)
# shellcheck source=sitl_common.sh
source "$REPO/scripts/sitl_common.sh"
install_traps

mkdir -p "$OUT"
OUT=$(cd "$OUT" && pwd)
"$PY" - "$OUT/meta.json" "$(git -C "$ORB" rev-parse HEAD 2>/dev/null || printf unknown)" \
    "$(git -C "$REPO" rev-parse HEAD 2>/dev/null || printf unknown)" "$NODE" "$RUNS" "$TIMEOUT" "$IDLE" \
    "$MODES" "$(nproc)" "${SRC[@]}" <<'PY'
import datetime, json, sys
out, orb, repo, node, runs, timeout, idle, modes, nproc, *bags = sys.argv[1:]
json.dump({"kind": "replay", "date_utc": datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
           "orbslam3_commit": orb, "repo_commit": repo, "node": node, "runs": int(runs), "timeout_s": int(timeout),
           "idle_exit_s": int(idle), "modes": modes.split(), "nproc": int(nproc), "bags": bags, "align": "se3"},
          open(out, "w"), indent=2)
PY

frames_of() {  # bag -> number of left images
    "$PY" -c 'import sys, yaml
m = yaml.safe_load(open(sys.argv[1] + "/metadata.yaml"))["rosbag2_bagfile_information"]
print(next((t["message_count"] for t in m["topics_with_message_count"] if t["topic_metadata"]["name"] == sys.argv[2]), 0))' "$1" "$CAM0"
}
for s in "${!SRC[@]}"; do
    mkdir -p "$OUT/$s"
    for f in cam0 imu; do
        "$PY" "$REPO/tools/sim_truth.py" --bag "${SRC[$s]}" --out "$OUT/$s/gt_$f.tum" --frame "$f" > /dev/null \
            || die "no truth from ${SRC[$s]}"
    done
    frames_of "${SRC[$s]}" > "$OUT/$s/frames"
done

wait_file() {  # file pid deadline
    local f=$1 pid=$2 deadline=$3
    while [[ ! -e $f ]]; do
        kill -0 "$pid" 2>/dev/null || return 1
        (( $(date +%s) < deadline )) || return 1
        sleep 0.2
    done
}

RUN_NO=0
run_one() {  # source mode i
    local s=$1 mode=$2 i=$3 d=$OUT/$1/$2/run$3 dom node_pg rec_pg play_pg status=ok rc=0 t0 deadline
    rm -rf -- "${d:?}"
    mkdir -p "$d/roslog"
    RUN_NO=$((RUN_NO + 1))
    dom=$(( ($$ + RUN_NO) % 100 + 1 ))
    echo "[run] $s $mode $i/$RUNS (ROS_DOMAIN_ID $dom)"
    t0=$(date +%s.%N)
    deadline=$(( $(date +%s) + TIMEOUT ))
    ( exec setsid env ROS_DOMAIN_ID="$dom" ROS_LOG_DIR="$d/roslog" "$NODE" --ros-args \
        -p mode:="$mode" -p vocabulary:="$ORB/Vocabulary/ORBvoc.txt" -p settings:="$SETTINGS" \
        -p out_dir:="$d" -p stats_file:="$d/node_stats.json" -p ready_file:="$d/node.ready" \
        -p idle_exit_s:="$IDLE".0 -p odom_topic:="$ODOM_TOPIC" \
        -p cam0_topic:="$CAM0" -p cam1_topic:="$CAM1" -p imu_topic:="$IMU" > "$d/node.log" 2>&1 ) &
    node_pg=$!; ACTIVE+=("$node_pg")
    ( exec setsid env ROS_DOMAIN_ID="$dom" ROS_LOG_DIR="$d/roslog" python3 "$REPO/tools/odom_recorder.py" \
        --topic "$ODOM_TOPIC" --csv "$d/odom.csv" --images-topic "$CAM0" --images-csv "$d/images.csv" \
        --stats "$d/recorder_stats.json" --ready-file "$d/recorder.ready" > "$d/recorder.log" 2>&1 ) &
    rec_pg=$!; ACTIVE+=("$rec_pg")
    if ! wait_file "$d/node.ready" "$node_pg" "$deadline" || ! wait_file "$d/recorder.ready" "$rec_pg" "$deadline"; then
        status=node_failed
    fi
    if [[ $status == ok ]]; then
        ( exec setsid env ROS_DOMAIN_ID="$dom" ROS_LOG_DIR="$d/roslog" ros2 bag play "${SRC[$s]}" \
            --topics "$CAM0" "$CAM1" "$IMU" --delay 3 --disable-keyboard-controls > "$d/bag_play.log" 2>&1 ) &
        play_pg=$!; ACTIVE+=("$play_pg")
        while kill -0 "$node_pg" 2>/dev/null; do
            if (( $(date +%s) >= deadline )); then status=timeout; break; fi
            sleep 0.5
        done
    fi
    if kill -0 "$node_pg" 2>/dev/null; then kill_group "$node_pg" INT 60 || true; fi
    wait "$node_pg" || rc=$?
    if [[ $status == ok && $rc -ne 0 ]]; then status=node_failed; fi
    sleep 1
    kill_group "$rec_pg" INT || true
    kill_active
    local wall
    wall=$(awk -v a="$t0" -v b="$(date +%s.%N)" 'BEGIN { printf "%.2f", b - a }')
    "$PY" "$REPO/tools/eval_sim_slam.py" --run "$d" --truth "$OUT/$s/gt_${REF[$mode]}.tum" \
        --frames "$(cat "$OUT/$s/frames")" > "$d/eval.log" 2>&1 || { [[ $status != ok ]] || status=eval_failed; }
    "$PY" - "$d" "$s" "$mode" "$i" "$status" "$rc" "$wall" <<'PY'
import json, sys
from pathlib import Path
d, s, mode, i, status, rc, wall = sys.argv[1:]
d = Path(d)
ev = None
try:
    ev = json.loads((d / "eval.json").read_text())
except (OSError, ValueError):
    if status == "ok":
        status = "eval_failed"
if status == "ok" and ev and ev["subscriber"].get("received", 0) == 0:
    status = "no_odometry"
json.dump({"source": s, "mode": mode, "run": int(i), "status": status, "node_exit_code": int(rc),
           "wall_s": float(wall), "eval": ev}, open(d / "run.json", "w"), indent=2)
print(f"  status {status}" + ("" if not ev or not ev.get("final") or "ate_rmse_m" not in ev["final"]
                              else f", final ATE {ev['final']['ate_rmse_m']:.3f} m"))
PY
}

for s in $(printf '%s\n' "${!SRC[@]}" | sort); do
    for m in $MODES; do
        for i in $(seq 1 "$RUNS"); do run_one "$s" "$m" "$i"; done
    done
done
"$PY" "$REPO/tools/summarize_sim_slam.py" --batch "$OUT" > /dev/null || die "summary failed"

left="${LEFT[*]:-}"   # groups that kill_group could not empty (review: a hung bag play has no run dir in its arguments)
own=$(printf "%s" "$OUT" | sed "s/[][\\.*^$+?(){}|/]/\\\\&/g")/[^/]+/[^/]+/run[0-9]+/
for p in $(pgrep -f -- "$own" || true); do [[ $p == "$$" ]] || left+=" $p"; done
if [[ -z $DAEMON_BEFORE ]] && pgrep -f '_ros2_daemon' >/dev/null 2>&1; then left+=" ros2 daemon"; fi
[[ -z $left ]] || die "processes left behind:$left"
echo "done: $OUT"
cat "$OUT/summary.md"
