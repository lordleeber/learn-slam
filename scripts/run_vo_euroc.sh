#!/usr/bin/env bash
# run_vo_euroc.sh — step-11/12: run our VO (vo/: build/vo/vo_run for the
# stereo front ends orb and klt, build/vo/mono_run for the monocular one,
# mono) N times per (sequence, front end), evaluate every run against the
# ground truth, summarise. The harness that step-13 (local BA) re-runs as
# its comparison.
#
# Per run (out/<seq>/<frontend>/run<i>/):
#   1. build/vo/vo_run (orb, klt) or build/vo/mono_run (mono) --seed i, in
#      its own process group (setsid), under `timeout` (TERM, then KILL 10 s
#      later); it writes traj.tum (the RECTIFIED left camera, the frame
#      ORB-SLAM3 stereo saves; mono: its longest segment) and its JSON
#      summary (vo.json: frames, lost frames, keyframes, inliers, ms/frame;
#      mono also its segments);
#   2. after it exits, kill whatever is left in its process group;
#   3. tools/eval_traj.py against the rectified cam0 ground truth
#      (tools/euroc_cam_gt.py --rectify-with cam1, made afresh per batch),
#      --align se3 for orb and klt, sim3 for mono (its scale is arbitrary);
#      then tools/scale_drift.py with the same alignment (scale.json:
#      estimated / true distance every 10 m; when it fails, e.g. a path
#      shorter than 10 m, run.json says scale_status "failed" and the ATE
#      stands);
#   4. run.json: status, exit code, wall time, lost frames, ATE / RPE,
#      scale drift.
#   status: ok | lost (finished, but some frame lost tracking) | crash |
#   timeout | no_trajectory | eval_failed.
#   The seed only shuffles the PnP correspondences (OpenCV's RANSAC
#   generator is fixed per process), so the runs differ through RANSAC alone.
# Then tools/summarize_vo.py writes summary.json and summary.md.
#
# Usage: scripts/run_vo_euroc.sh [--runs N] [--seqs "SEQ ..."]
#            [--frontends "orb klt mono"] [--ba-window W] [--ba-max-frames N]
#            [--timeout SECONDS] [--out DIR]
#   --ba-window W: step-13 local BA in vo_run (orb, klt) over the last W
#   keyframe spans (default 0: off); mono has no BA and refuses W > 0.
#   --ba-max-frames N: at most N poses per BA (vo_run's flag; default 0, all).
#   --out must not hold an earlier batch: use a new one.
#   defaults: --runs 5 --seqs MH_01_easy --frontends "orb klt"
#             --timeout 900 --out out/vo_euroc
# Env: VO_BUILD (default build/vo), EUROC_DIR (default datasets/euroc),
#      LEARN_SLAM_EVAL_PYTHON (default .venv/bin/python)
# Exit: 0 batch finished (lost or failed runs are data, see summary), 1
#       missing input or a process left behind, 2 usage error. On
#       SIGINT/SIGTERM it kills the running vo_run's process group and exits 130/143.
set -euo pipefail

REPO=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
BUILD=${VO_BUILD:-$REPO/build/vo}
EUROC=${EUROC_DIR:-$REPO/datasets/euroc}
PY=${LEARN_SLAM_EVAL_PYTHON:-$REPO/.venv/bin/python}

RUNS=5
SEQS="MH_01_easy"
FRONTENDS="orb klt"
BA_WINDOW=0
BA_MAX_FRAMES=0
TIMEOUT=900
OUT=$REPO/out/vo_euroc

usage() { sed -n '/^# Usage:/,/^# Exit:/p' "$0" >&2; echo "error: $*" >&2; exit 2; }
die() { echo "ERROR: $*" >&2; exit 1; }

while (($#)); do
    case $1 in
        --runs)      [[ $# -ge 2 ]] || usage "$1 needs a value"; RUNS=$2; shift 2 ;;
        --seqs)      [[ $# -ge 2 ]] || usage "$1 needs a value"; SEQS=$2; shift 2 ;;
        --frontends) [[ $# -ge 2 ]] || usage "$1 needs a value"; FRONTENDS=$2; shift 2 ;;
        --ba-window) [[ $# -ge 2 ]] || usage "$1 needs a value"; BA_WINDOW=$2; shift 2 ;;
        --ba-max-frames) [[ $# -ge 2 ]] || usage "$1 needs a value"; BA_MAX_FRAMES=$2; shift 2 ;;
        --timeout)   [[ $# -ge 2 ]] || usage "$1 needs a value"; TIMEOUT=$2; shift 2 ;;
        --out)       [[ $# -ge 2 ]] || usage "$1 needs a value"; OUT=$2; shift 2 ;;
        *) usage "unknown argument '$1'" ;;
    esac
done
[[ $RUNS =~ ^[1-9][0-9]*$ ]] || usage "--runs must be a positive integer, got '$RUNS'"
[[ $TIMEOUT =~ ^[1-9][0-9]*$ ]] || usage "--timeout must be a positive integer, got '$TIMEOUT'"
# the same ranges as vo_run (and no leading zero: bash would read it as octal)
[[ $BA_WINDOW =~ ^(0|[1-9][0-9]*)$ && ${#BA_WINDOW} -le 3 && $BA_WINDOW -le 100 ]] ||
    usage "--ba-window must be an integer 0..100, got '$BA_WINDOW'"
[[ $BA_MAX_FRAMES =~ ^(0|[1-9][0-9]*)$ && ${#BA_MAX_FRAMES} -le 6 && $BA_MAX_FRAMES -le 100000 ]] ||
    usage "--ba-max-frames must be an integer 0..100000, got '$BA_MAX_FRAMES'"
[[ -n ${SEQS// /} ]] || usage "--seqs is empty"
[[ -n ${FRONTENDS// /} ]] || usage "--frontends is empty"
for f in $FRONTENDS; do [[ $f == orb || $f == klt || $f == mono ]] || usage "unknown front end '$f' (known: orb klt mono)"; done
if [[ $BA_WINDOW -gt 0 ]]; then
    for f in $FRONTENDS; do [[ $f != mono ]] || usage "--ba-window: the mono front end has no BA"; done
fi
exe_of() { if [[ $1 == mono ]]; then echo "$BUILD/mono_run"; else echo "$BUILD/vo_run"; fi; }
align_of() { if [[ $1 == mono ]]; then echo sim3; else echo se3; fi; }

# ---- inputs -----------------------------------------------------------------
for f in $FRONTENDS; do [[ -x $(exe_of "$f") ]] || die "missing $(exe_of "$f"); run scripts/build_vo.sh"; done
for s in $SEQS; do
    for f in state_groundtruth_estimate0/data.csv cam0/data.csv cam0/sensor.yaml cam1/data.csv cam1/sensor.yaml; do
        [[ -s $EUROC/$s/mav0/$f ]] || die "EuRoC $s: $f not found under $EUROC; run scripts/fetch_euroc.sh $s"
    done
done
[[ -x $PY ]] || die "no Python for the evaluation at $PY; run scripts/setup_third_party.sh evo"

# ---- process-group bookkeeping (rule 8, as run_orbslam3_euroc.sh) ---------
PGID=
LEFT=()
gone() { ! kill -0 -- "-$1" 2>/dev/null; }
kill_group() {
    local g=$1 i
    gone "$g" && return 0
    kill -TERM -- "-$g" 2>/dev/null || return 0
    for i in 1 2 3 4 5 6 7 8 9 10; do gone "$g" && return 0; sleep 0.2; done
    kill -KILL -- "-$g" 2>/dev/null || return 0
    for i in 1 2 3 4 5 6 7 8 9 10; do gone "$g" && return 0; sleep 0.2; done
    return 1
}
on_signal() {
    local code=$1
    trap - INT TERM
    if [[ -n $PGID ]]; then kill_group "$PGID"; fi
    echo "interrupted: killed the running vo_run (process group ${PGID:-none})" >&2
    exit "$code"
}
trap 'on_signal 130' INT
trap 'on_signal 143' TERM
trap 'if [[ -n $PGID ]]; then kill_group "$PGID"; fi' EXIT

if [[ -d $OUT ]] && [[ -n $(find "$OUT" -mindepth 4 -maxdepth 4 -name run.json -print -quit) ]]; then
    die "$OUT already holds an earlier batch; give a new --out"
fi
mkdir -p "$OUT"
OUT=$(cd "$OUT" && pwd)
{
    echo "{"
    echo "  \"date_utc\": \"$(date -u +%Y-%m-%dT%H:%M:%SZ)\","
    echo "  \"repo_commit\": \"$(git -C "$REPO" rev-parse HEAD 2>/dev/null || printf unknown)\","
    # vo_run compiles vo/ and step-9's vision/ (vo/CMakeLists.txt)
    echo "  \"repo_dirty\": $(if git -C "$REPO" diff --quiet HEAD -- vo vision 2>/dev/null; then printf false; else printf true; fi),"
    echo "  \"nproc\": $(nproc),"
    echo "  \"runs\": $RUNS, \"timeout_s\": $TIMEOUT,"
    echo "  \"seqs\": \"$SEQS\", \"frontends\": \"$FRONTENDS\", \"ba_window\": $BA_WINDOW, \"ba_max_frames\": $BA_MAX_FRAMES"
    echo "}"
} > "$OUT/meta.json"

run_one() {  # seq frontend i
    local seq=$1 fe=$2 i=$3
    local d=$OUT/$seq/$fe/run$i
    rm -rf -- "${d:?}"
    mkdir -p "$d"
    echo "[run] $seq $fe $i/$RUNS"
    local t0 t1 rc=0
    t0=$(date +%s.%N)
    local args=(--seq "$EUROC/$seq" --seed "$i" --out "$d/traj.tum")
    [[ $fe == mono ]] || args+=(--frontend "$fe")
    [[ $BA_WINDOW -eq 0 ]] || args+=(--ba-window "$BA_WINDOW")
    [[ $BA_MAX_FRAMES -eq 0 || $fe == mono ]] || args+=(--ba-max-frames "$BA_MAX_FRAMES")
    ( exec setsid timeout -k 10 "$TIMEOUT" "$(exe_of "$fe")" "${args[@]}" > "$d/vo.json" 2> "$d/vo.log" ) &
    PGID=$!
    wait "$PGID" || rc=$?
    t1=$(date +%s.%N)
    kill_group "$PGID" || LEFT+=("$PGID")
    PGID=
    local wall status=ok eval_rc=0 align
    align=$(align_of "$fe")
    wall=$(awk -v a="$t0" -v b="$t1" 'BEGIN { printf "%.2f", b - a }')
    if [[ $rc -eq 124 ]] || [[ $rc -eq 137 && ${wall%.*} -ge $TIMEOUT ]]; then status=timeout
    elif [[ $rc -ne 0 ]]; then status=crash
    elif [[ ! -s $d/traj.tum ]]; then status=no_trajectory
    else
        "$PY" "$REPO/tools/eval_traj.py" --est "$d/traj.tum" --est-format tum \
            --ref "$OUT/$seq/gt_cam0_rect.tum" --ref-format tum --align "$align" \
            --out-dir "$d" > "$d/eval.log" 2>&1 || eval_rc=$?
        [[ $eval_rc -eq 0 ]] || status=eval_failed
        if [[ $eval_rc -eq 0 ]]; then
            # its own status: a path shorter than one 10 m piece (a short mono
            # segment, --max-frames) has no drift curve, but its ATE stands
            "$PY" "$REPO/tools/scale_drift.py" --est "$d/traj.tum" --est-format tum \
                --ref "$OUT/$seq/gt_cam0_rect.tum" --ref-format tum --align "$align" \
                > "$d/scale.json" 2> "$d/scale.log" || rm -f -- "$d/scale.json"
        fi
    fi
    "$PY" - "$d" "$seq" "$fe" "$i" "$rc" "$status" "$wall" "$align" <<'PY'
import json, sys
from pathlib import Path
d, seq, fe, i, rc, status, wall, align = sys.argv[1:]
d = Path(d)
rec = {"seq": seq, "frontend": fe, "run": int(i), "seed": int(i), "exit_code": int(rc),
       "status": status, "wall_s": float(wall), "reference": "cam0_rect", "align": align}
try:
    vo = json.loads((d / "vo.json").read_text())
    # mono_run has no longest_lost_run: a lost frame starts a new segment
    rec.update(frames=vo["frames"], lost=vo["lost"], longest_lost_run=vo.get("longest_lost_run"),
               keyframes=vo["keyframes"], inliers_median=vo["inliers"]["median"],
               inliers_min=vo.get("inliers_min"),
               written_poses=vo.get("written_poses", vo["frames"]),
               segments=len(vo["segments"]) if "segments" in vo else None,
               first_pose_frame=vo.get("first_pose_frame", 0),
               ms_per_frame_median=vo["ms_per_frame"]["median"], ms_per_frame_mean=vo["ms_per_frame"].get("mean"),
               ba_window=vo.get("ba_window", 0), ba_runs=vo.get("ba", {}).get("runs", 0),
               ba_ms_mean=vo.get("ba", {}).get("ms", {}).get("mean"))
except (OSError, ValueError, KeyError):
    pass  # a crash leaves no summary: status says so
m = d / "metrics.json"
if status == "ok" and not m.exists():
    status = rec["status"] = "eval_failed"  # exit 0 but nothing to read: no ATE behind "ok"
if status == "ok":
    met = json.loads(m.read_text())
    rec.update(ate_rmse_m=met["ate"]["rmse"], ate_median_m=met["ate"]["median"],
               rpe_rmse_m=met["rpe"]["rmse"], n_matched=met["n_matched"], align_scale=met["align_scale"])
    try:
        sc = json.loads((d / "scale.json").read_text())
        rec.update(scale_status="ok", scale_ratios=[s["ratio"] for s in sc["segments"]],
                   scale_ratio_min=sc["ratio"]["min"], scale_ratio_max=sc["ratio"]["max"],
                   scale_last_over_first=sc["ratio"]["last_over_first"])
    except (OSError, ValueError, KeyError):
        rec["scale_status"] = "failed"  # see scale.log
    if rec.get("lost"):
        rec["status"] = "lost"
(d / "run.json").write_text(json.dumps(rec, indent=2) + "\n")
print(f"  -> {rec['status']}, exit {rc}, {rec['wall_s']} s, lost {rec.get('lost', '?')}"
      + (f", ATE {rec['ate_rmse_m']:.4f} m" if "ate_rmse_m" in rec else ""))
PY
}

for s in $SEQS; do
    mkdir -p "$OUT/$s"
    "$PY" "$REPO/tools/euroc_cam_gt.py" --mav0 "$EUROC/$s/mav0" --rectify-with cam1 \
        --out "$OUT/$s/gt_cam0_rect.tum"
done
for s in $SEQS; do
    for f in $FRONTENDS; do
        for ((i = 1; i <= RUNS; i++)); do run_one "$s" "$f" "$i"; done
    done
done

"$PY" "$REPO/tools/summarize_vo.py" --out-dir "$OUT"

left=${LEFT[*]:-}
# a command line that STARTS with our vo_run (how run_one starts it), compared
# as text: the build path may hold regex characters
for exe in vo_run mono_run; do
    if pgrep -af -- "$exe" 2>/dev/null \
        | awk -v p="$BUILD/$exe " '{ c = substr($0, index($0, " ") + 1) } index(c, p) == 1 { f = 1 } END { exit !f }'; then
        left+=" ($exe still running)"
    fi
done
[[ -z $left ]] || die "processes left behind in process group(s):$left"
echo "pgrep: no process left behind"
echo "done: $OUT/summary.md"
