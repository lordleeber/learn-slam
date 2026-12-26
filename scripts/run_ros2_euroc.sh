#!/usr/bin/env bash
# run_ros2_euroc.sh — EuRoC through ROS 2 Jazzy: ros2 bag play -> SLAM node
# -> an INDEPENDENT recorder; N runs per (sequence, mode), every run measured
# at the recorder (ROADMAP step-3, rule 4) and evaluated against ground truth.
#
# Per run (out/<seq>/<mode>/run<i>/), each process in its own process group
# (setsid) and its own ROS_DOMAIN_ID, discovery limited to this machine:
#   1. the node (build/ros2/learn_slam_orbslam3/orbslam3_node, ORB-SLAM3 with
#      the same vocabulary and Examples/<mode>/EuRoC.yaml as step-2; viewer
#      off; idle exit after --idle-exit s without input, so it ends by itself
#      once the bag is over, after processing every queued frame, and then
#      saves f_traj.txt / kf_traj.txt like the examples);
#   2. tools/odom_recorder.py: subscribes to /learn_slam/orbslam3/odom
#      (RELIABLE/VOLATILE, the node's offer; --qos-mismatch asks
#      TRANSIENT_LOCAL instead, which can never match: G5) and to
#      /cam0/image_raw (arrival times, for the latency);
#   3. once both have written their ready file: ros2 bag play of
#      datasets/euroc/<seq>/ros2 (scripts/convert_euroc_bag.sh), only
#      /cam0/image_raw /cam1/image_raw /imu0, after a 3 s delay so discovery
#      has matched everybody before the first message;
#   4. wait for the node to end; a run that is not over after --timeout s is
#      killed (status timeout); then SIGINT the recorder, kill whatever is left
#      in the three groups and check that each group is gone (rule 8);
#   5. evaluate, with the same references and alignment as step-2:
#        online = the poses the RECORDER received (tools/odom_stats.py: count,
#                 coverage = received / cam0 frames in the bag, rate,
#                 monotonic stamps, latency = odom arrival - image arrival);
#        online_last_segment = the received poses from the last world-frame
#                 change on: node stats "map_changes" (new or reset map, IMU
#                 initialisation, loop correction, global BA; patch 0005) and
#                 every jump > 0.5 m (the stream can switch frames some
#                 frames after the mark), i.e. one world frame;
#        final  = the node's f_traj.txt (what step-2 measured);
#      mono vs cam0, stereo vs rectified cam0, inertial vs body (data.csv);
#      Sim(3) for mono, SE(3) otherwise;
#   6. run.json; at the end tools/summarize_ros2_euroc.py compares every
#      combination with scripts/baselines/step02_orbslam3_euroc.json (rule 6).
# status: ok | no_odometry (nothing reached the recorder) | node_failed (no
#   ready file, or the node exited != 0) | timeout | eval_failed.
#
# Usage: scripts/run_ros2_euroc.sh [--runs N] [--seqs "SEQ ..."]
#            [--modes "MODE ..."] [--timeout SECONDS] [--out DIR]
#            [--node PATH] [--idle-exit SECONDS] [--qos-mismatch]
#   defaults: --runs 5 --seqs "MH_01_easy V1_02_medium"
#             --modes "mono stereo mono_inertial stereo_inertial"
#             --timeout 900 --out out/ros2_euroc --idle-exit 5
#             --node build/ros2/learn_slam_orbslam3/orbslam3_node
#   --idle-exit 0 turns the node's idle exit off (it then only ends by the
#   timeout; used by the tests). --out must not hold an earlier batch.
# Env: ORBSLAM3_DIR (default third_party/src/orbslam3), EUROC_DIR (default
#      datasets/euroc), LEARN_SLAM_EVAL_PYTHON (default .venv/bin/python)
# Exit: 0 batch finished (failed runs are data, see summary), 1 missing input
#       or a process left behind, 2 usage error; on SIGINT/SIGTERM it kills
#       the running groups and exits 130/143.
set -euo pipefail

REPO=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
ORB=${ORBSLAM3_DIR:-$REPO/third_party/src/orbslam3}
EUROC=${EUROC_DIR:-$REPO/datasets/euroc}
PY=${LEARN_SLAM_EVAL_PYTHON:-$REPO/.venv/bin/python}
BASELINE=$REPO/scripts/baselines/step02_orbslam3_euroc.json

RUNS=5
SEQS="MH_01_easy V1_02_medium"
MODES="mono stereo mono_inertial stereo_inertial"
TIMEOUT=900
OUT=$REPO/out/ros2_euroc
NODE=$REPO/build/ros2/learn_slam_orbslam3/orbslam3_node
IDLE=5
QOS_MISMATCH=no
ODOM_TOPIC=/learn_slam/orbslam3/odom

usage() { sed -n '/^# Usage:/,/^# Env:/p' "$0" >&2; echo "error: $*" >&2; exit 2; }
die() { echo "ERROR: $*" >&2; exit 1; }

while (($#)); do
    case $1 in
        --runs)    [[ $# -ge 2 ]] || usage "$1 needs a value"; RUNS=$2; shift 2 ;;
        --seqs)    [[ $# -ge 2 ]] || usage "$1 needs a value"; SEQS=$2; shift 2 ;;
        --modes)   [[ $# -ge 2 ]] || usage "$1 needs a value"; MODES=$2; shift 2 ;;
        --timeout) [[ $# -ge 2 ]] || usage "$1 needs a value"; TIMEOUT=$2; shift 2 ;;
        --out)     [[ $# -ge 2 ]] || usage "$1 needs a value"; OUT=$2; shift 2 ;;
        --node)    [[ $# -ge 2 ]] || usage "$1 needs a value"; NODE=$2; shift 2 ;;
        --idle-exit) [[ $# -ge 2 ]] || usage "$1 needs a value"; IDLE=$2; shift 2 ;;
        --qos-mismatch) QOS_MISMATCH=yes; shift ;;
        *) usage "unknown argument '$1'" ;;
    esac
done
[[ $RUNS =~ ^[1-9][0-9]*$ ]] || usage "--runs must be a positive integer, got '$RUNS'"
[[ $TIMEOUT =~ ^[1-9][0-9]*$ ]] || usage "--timeout must be a positive integer, got '$TIMEOUT'"
[[ $IDLE =~ ^[0-9]+$ ]] || usage "--idle-exit must be a whole number of seconds, got '$IDLE'"

declare -A DIR=([mono]=Monocular [stereo]=Stereo
                [mono_inertial]=Monocular-Inertial [stereo_inertial]=Stereo-Inertial)
declare -A REF=([mono]=cam0 [stereo]=cam0_rect [mono_inertial]=body [stereo_inertial]=body)
declare -A ALIGN=([mono]=sim3 [stereo]=se3 [mono_inertial]=se3 [stereo_inertial]=se3)
for m in $MODES; do [[ -n ${DIR[$m]:-} ]] || usage "unknown mode '$m' (known: ${!DIR[*]})"; done
for s in $SEQS; do
    [[ $s =~ ^(MH_0[1-5]|V[12]_0[1-3])_[a-z]+$ ]] || usage "unknown EuRoC sequence '$s'"
done

# ---- inputs -----------------------------------------------------------------
[[ -x $NODE ]] || die "no node at $NODE; run scripts/build_ros2_pkgs.sh"
[[ -s $ORB/Vocabulary/ORBvoc.txt ]] || die "no ORB-SLAM3 vocabulary under $ORB; run scripts/setup_third_party.sh orbslam3"
for m in $MODES; do
    [[ -f $ORB/Examples/${DIR[$m]}/EuRoC.yaml ]] || die "missing $ORB/Examples/${DIR[$m]}/EuRoC.yaml"
done
for s in $SEQS; do
    [[ -f $EUROC/$s/ros2/metadata.yaml && -s $EUROC/$s/ros2_bag_report.json ]] \
        || die "no ROS 2 bag for $s under $EUROC; run scripts/convert_euroc_bag.sh $s"
    [[ -s $EUROC/$s/mav0/state_groundtruth_estimate0/data.csv ]] \
        || die "EuRoC $s ground truth missing; run scripts/fetch_euroc.sh $s"
done
[[ -x $PY ]] || die "no Python for the evaluation at $PY; run scripts/setup_third_party.sh evo"
# shellcheck source=ros2_env.sh
source "$REPO/scripts/ros2_env.sh"   # the node's libraries come from here
if ldd "$NODE" | grep -q 'not found'; then
    die "$NODE cannot load its libraries:
$(ldd "$NODE" | grep 'not found')"
fi
DAEMON_BEFORE=$(pgrep -f '_ros2_daemon' || true)

# ---- process groups (rule 8) ----------------------------------------------------
NODE_SAVE_GRACE=60   # s between SIGINT and SIGKILL for a timed-out node
ACTIVE=()   # process groups of the current run
LEFT=()     # groups still alive after kill_group's KILL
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
on_signal() {
    trap - INT TERM
    kill_active
    echo "interrupted: killed the running groups" >&2
    exit "$1"
}
trap 'on_signal 130' INT
trap 'on_signal 143' TERM
trap 'kill_active' EXIT

if [[ -d $OUT ]] && [[ -n $(find "$OUT" -mindepth 4 -maxdepth 4 -name run.json -print -quit) ]]; then
    die "$OUT already holds an earlier batch; give a new --out"
fi
mkdir -p "$OUT"
OUT=$(cd "$OUT" && pwd)
{
    echo "{"
    echo "  \"date_utc\": \"$(date -u +%Y-%m-%dT%H:%M:%SZ)\","
    echo "  \"node\": \"$NODE\","
    echo "  \"orbslam3_commit\": \"$(git -C "$ORB" rev-parse HEAD 2>/dev/null || printf unknown)\","
    echo "  \"ros_distro\": \"${ROS_DISTRO:-}\", \"rmw\": \"${RMW_IMPLEMENTATION:-default}\","
    echo "  \"nproc\": $(nproc), \"runs\": $RUNS, \"timeout_s\": $TIMEOUT, \"idle_exit_s\": $IDLE,"
    echo "  \"qos_mismatch\": \"$QOS_MISMATCH\", \"seqs\": \"$SEQS\", \"modes\": \"$MODES\""
    echo "}"
} > "$OUT/meta.json"

# camera ground truths, made afresh every batch (as run_orbslam3_euroc.sh)
for s in $SEQS; do
    mkdir -p "$OUT/$s"
    for m in $MODES; do
        case ${REF[$m]} in
            cam0) "$PY" "$REPO/tools/euroc_cam_gt.py" --mav0 "$EUROC/$s/mav0" --out "$OUT/$s/gt_cam0.tum" ;;
            cam0_rect) "$PY" "$REPO/tools/euroc_cam_gt.py" --mav0 "$EUROC/$s/mav0" \
                          --rectify-with cam1 --out "$OUT/$s/gt_cam0_rect.tum" ;;
        esac
    done
done

wait_file() {  # file pid deadline -> 0 when the file exists, 1 if pid died or time ran out
    local f=$1 pid=$2 deadline=$3
    while [[ ! -e $f ]]; do
        kill -0 "$pid" 2>/dev/null || return 1
        (( $(date +%s) < deadline )) || return 1
        sleep 0.2
    done
}

RUN_NO=0
run_one() {  # seq mode i
    local seq=$1 mode=$2 i=$3
    local d=$OUT/$seq/$mode/run$i bag=$EUROC/$seq/ros2 dom node_pg rec_pg bag_pg
    local status=ok node_rc=-1 t0 t1 deadline
    rm -rf -- "${d:?}"
    mkdir -p "$d/roslog"
    RUN_NO=$((RUN_NO + 1))
    dom=$(( ($$ + RUN_NO) % 100 + 1 ))
    echo "[run] $seq $mode $i/$RUNS (ROS_DOMAIN_ID $dom)"
    t0=$(date +%s.%N)
    deadline=$(( $(date +%s) + TIMEOUT ))
    local -a qos=()
    [[ $QOS_MISMATCH == yes ]] && qos=(--durability transient_local)
    # setsid in a background subshell: the subshell is not a group leader, so
    # setsid does not fork and $! is the new group's id
    ( exec setsid env ROS_DOMAIN_ID="$dom" ROS_LOG_DIR="$d/roslog" "$NODE" --ros-args \
        -p mode:="$mode" -p vocabulary:="$ORB/Vocabulary/ORBvoc.txt" \
        -p settings:="$ORB/Examples/${DIR[$mode]}/EuRoC.yaml" -p out_dir:="$d" \
        -p stats_file:="$d/node_stats.json" -p ready_file:="$d/node.ready" \
        -p idle_exit_s:="$IDLE".0 -p odom_topic:="$ODOM_TOPIC" > "$d/node.log" 2>&1 ) &
    node_pg=$!; ACTIVE+=("$node_pg")
    ( exec setsid env ROS_DOMAIN_ID="$dom" ROS_LOG_DIR="$d/roslog" python3 "$REPO/tools/odom_recorder.py" \
        --topic "$ODOM_TOPIC" --csv "$d/odom.csv" --images-csv "$d/images.csv" \
        --stats "$d/recorder_stats.json" --ready-file "$d/recorder.ready" "${qos[@]}" \
        > "$d/recorder.log" 2>&1 ) &
    rec_pg=$!; ACTIVE+=("$rec_pg")
    if ! wait_file "$d/node.ready" "$node_pg" "$deadline"; then
        status=node_failed
    elif ! wait_file "$d/recorder.ready" "$rec_pg" "$deadline"; then
        status=node_failed
        echo "  recorder did not start (see $d/recorder.log)" >&2
    fi
    if [[ $status == ok ]]; then
        ( exec setsid env ROS_DOMAIN_ID="$dom" ROS_LOG_DIR="$d/roslog" ros2 bag play "$bag" \
            --topics /cam0/image_raw /cam1/image_raw /imu0 --delay 3 --disable-keyboard-controls \
            > "$d/bag_play.log" 2>&1 ) &
        bag_pg=$!; ACTIVE+=("$bag_pg")
        while kill -0 "$node_pg" 2>/dev/null; do
            if (( $(date +%s) >= deadline )); then status=timeout; break; fi
            sleep 0.5
        done
    fi
    if kill -0 "$node_pg" 2>/dev/null; then
        # let ORB-SLAM3 save if it still can: Shutdown and two trajectory
        # files on a big map can take longer than the usual 10 s
        kill_group "$node_pg" INT "$NODE_SAVE_GRACE" || true
    fi
    node_rc=0
    wait "$node_pg" || node_rc=$?
    if [[ $status == ok && $node_rc -ne 0 ]]; then status=node_failed; fi
    # the recorder last: everything the node sent has had time to arrive
    sleep 1
    kill_group "$rec_pg" INT || true
    wait "$rec_pg" || true
    kill_active
    t1=$(date +%s.%N)
    evaluate_one "$seq" "$mode" "$i" "$status" "$node_rc" \
        "$(awk -v a="$t0" -v b="$t1" 'BEGIN { printf "%.2f", b - a }')"
}

evaluate_one() {  # seq mode i status node_rc wall
    local seq=$1 mode=$2 i=$3 status=$4 node_rc=$5 wall=$6
    local d=$OUT/$seq/$mode/run$i ref ref_format frames
    case ${REF[$mode]} in
        cam0)      ref=$OUT/$seq/gt_cam0.tum ref_format=tum ;;
        cam0_rect) ref=$OUT/$seq/gt_cam0_rect.tum ref_format=tum ;;
        body)      ref=$EUROC/$seq/mav0/state_groundtruth_estimate0/data.csv ref_format=euroc ;;
    esac
    frames=$("$PY" -c 'import json,sys; print(json.load(open(sys.argv[1]))["topics"]["/cam0/image_raw"]["count"])' \
        "$EUROC/$seq/ros2_bag_report.json")
    # the frames at which ORB-SLAM3 changed its map (node stats) cut the
    # received stream into pieces in one world frame each
    local -a splits=()
    if [[ -s $d/node_stats.json ]] && "$PY" -c 'import json,sys; json.load(open(sys.argv[1]))' \
            "$d/node_stats.json" 2>/dev/null; then
        mapfile -t splits < <("$PY" -c 'import json,sys
for c in json.load(open(sys.argv[1])).get("map_changes", []): print(c["stamp_ns"])' "$d/node_stats.json")
    fi
    if [[ -f $d/odom.csv ]]; then
        "$PY" "$REPO/tools/odom_stats.py" --odom-csv "$d/odom.csv" --images-csv "$d/images.csv" \
            --frames "$frames" --json "$d/subscriber.json" --tum "$d/online.tum" \
            --split-at-ns "${splits[@]}" --split-at-jumps --tum-last-segment "$d/online_last_segment.tum" \
            || { [[ $status != ok ]] || status=eval_failed; }
    fi
    local received=0
    [[ -s $d/subscriber.json ]] && received=$("$PY" -c 'import json,sys; print(json.load(open(sys.argv[1]))["received"])' "$d/subscriber.json")
    if [[ $status == ok && $received -eq 0 ]]; then status=no_odometry; fi
    local rc=0
    if ((received > 0)); then
        "$PY" "$REPO/tools/eval_traj.py" --est "$d/online.tum" --est-format tum --ref "$ref" \
            --ref-format "$ref_format" --align "${ALIGN[$mode]}" --out-dir "$d/eval_online" \
            > "$d/eval_online.log" 2>&1 || rc=$?
        if [[ $rc -ne 0 && $status == ok ]]; then status=eval_failed; fi
    fi
    if [[ -s $d/online_last_segment.tum ]]; then
        "$PY" "$REPO/tools/eval_traj.py" --est "$d/online_last_segment.tum" --est-format tum \
            --ref "$ref" --ref-format "$ref_format" --align "${ALIGN[$mode]}" \
            --out-dir "$d/eval_online_last" > "$d/eval_online_last.log" 2>&1 || true
    fi
    if [[ -s $d/f_traj.txt ]]; then
        "$PY" "$REPO/tools/eval_traj.py" --est "$d/f_traj.txt" --est-format orbslam3 --ref "$ref" \
            --ref-format "$ref_format" --align "${ALIGN[$mode]}" --out-dir "$d/eval_final" \
            > "$d/eval_final.log" 2>&1 || true
    fi
    "$PY" - "$d" "$seq" "$mode" "$i" "$status" "$node_rc" "$wall" "$frames" "${REF[$mode]}" \
        "${ALIGN[$mode]}" <<'PY'
import json, sys
from pathlib import Path
d, seq, mode, i, status, rc, wall, frames, ref, align = sys.argv[1:]
d = Path(d)
unreadable = []
def load(p):
    # a file cut off by a kill is data about that run, not a reason to stop
    # the batch: it reads as missing and the run as eval_failed
    f = d / p
    if not (f.is_file() and f.stat().st_size):
        return None
    try:
        return json.loads(f.read_text())
    except ValueError:
        unreadable.append(p)
        return None
def ate(sub):
    m = load(f"{sub}/metrics.json")
    return None if m is None else {"ate_rmse_m": m["ate"]["rmse"], "rpe_rmse_m": m["rpe"]["rmse"],
                                   "scale": m["align_scale"], "n_matched": m["n_matched"]}
node = load("node_stats.json")
if node:
    node.pop("imu_per_frame", None)
sub, recs = load("subscriber.json"), load("recorder_stats.json")
if unreadable and status == "ok":
    status = "eval_failed"
rec = {"seq": seq, "mode": mode, "run": int(i), "status": status, "node_exit_code": int(rc),
       "wall_s": float(wall), "frames_bag": int(frames), "reference": ref, "align": align,
       "node": node, "subscriber": sub, "recorder": recs, "unreadable": unreadable,
       "online": ate("eval_online") or {}, "online_last_segment": ate("eval_online_last") or {},
       "final": ate("eval_final") or {}}
(d / "run.json").write_text(json.dumps(rec, indent=2) + "\n")
s = rec["subscriber"] or {}
print(f"  -> {status}, node exit {rc}, {rec['wall_s']} s, received {s.get('received', 0)}/{frames}"
      + (f", online ATE {rec['online']['ate_rmse_m']:.4f} m" if rec["online"] else "")
      + (f", final ATE {rec['final']['ate_rmse_m']:.4f} m" if rec["final"] else ""))
PY
}

for s in $SEQS; do
    for m in $MODES; do
        for ((i = 1; i <= RUNS; i++)); do run_one "$s" "$m" "$i"; done
    done
done

"$PY" "$REPO/tools/summarize_ros2_euroc.py" --out-dir "$OUT" --baseline "$BASELINE"

# ---- nothing may be left behind -------------------------------------------------
# every group was killed and checked empty after its run; also look for this
# batch's own programs still running: the node or the recorder with this
# batch's output directory in their arguments (not just any process naming
# the directory: a shell that tails a log there is not ours), ros2 bag play,
# and a ROS 2 CLI daemon this batch may have started
left=${LEFT[*]:-}
ere_quote() { printf '%s' "$1" | sed 's/[][\.*^$+?(){}|/]/\\&/g'; }
own="($(ere_quote "$(basename "$NODE")")|odom_recorder\.py) .*$(ere_quote "$OUT")/"
if pgrep -f -- "$own" >/dev/null 2>&1; then left+=" $(pgrep -af -- "$own" | cut -c1-200)"; fi
bagpat="bag play .*$(ere_quote "$EUROC")/"
if pgrep -f -- "$bagpat" >/dev/null 2>&1; then left+=" $(pgrep -af -- "$bagpat" | cut -c1-200)"; fi
if [[ -z $DAEMON_BEFORE ]] && pgrep -f '_ros2_daemon' >/dev/null 2>&1; then left+=" $(pgrep -af '_ros2_daemon' | cut -c1-200)"; fi
[[ -z $left ]] || die "processes left behind:$left"
echo "pgrep: no process left behind"
echo "done: $OUT/summary.md"
