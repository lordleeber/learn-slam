#!/usr/bin/env bash
# run_orbslam3_euroc.sh — run ORB-SLAM3's EuRoC examples N times per
# (sequence, mode), evaluate every run against ground truth, summarise.
#
# ORB-SLAM3 is multi-threaded and its results differ from run to run
# (ROADMAP G2), so one number means little: this script is the baseline
# harness that every later SLAM step re-runs (rule 7).
#
# Per run (out/<seq>/<mode>/run<i>/):
#   1. run the example with the viewer OFF (LEARN_SLAM_ORBSLAM3_VIEWER=0,
#      patches/orbslam3/0003; G3), inside its own process group (setsid),
#      under `timeout` (TERM, then KILL 10 s later); the example writes
#      f_traj.txt into its current directory, so it runs inside run<i>/;
#   2. after it exits, kill whatever is left in its process group;
#   3. evaluate with tools/eval_traj.py:
#        mono, stereo                 -> T_w_c0 (left camera) vs the cam0
#                                        ground truth (tools/euroc_cam_gt.py)
#        mono_inertial, stereo_inertial -> T_w_b (IMU body) vs data.csv
#      alignment Sim(3) for mono (scale is not observable), SE(3) otherwise,
#      as in the ORB-SLAM3 paper;
#   4. write run.json: status, exit code, wall time, frames, poses, coverage,
#      number of maps in the atlas, ATE / RPE.
#   status: ok | crash_after_save (exit != 0 but a trajectory that
#   evaluates) | crash | timeout | no_trajectory | eval_failed.
#   "failed" = every status without an ATE.
# Then tools/summarize_orbslam3.py writes summary.json and summary.md
# (median / min / max over the runs that have an ATE, failures counted).
#
# Usage: scripts/run_orbslam3_euroc.sh [--runs N] [--seqs "SEQ ..."]
#            [--modes "MODE ..."] [--timeout SECONDS] [--out DIR]
#   defaults: --runs 5 --seqs "MH_01_easy V1_02_medium"
#             --modes "mono stereo mono_inertial stereo_inertial"
#             --timeout 900 --out out/orbslam3_euroc
# Env: ORBSLAM3_DIR (default third_party/src/orbslam3), EUROC_DIR (default
#      datasets/euroc), LEARN_SLAM_EVAL_PYTHON (default .venv/bin/python)
# Exit: 0 batch finished (failed runs are data, see summary), 1 missing
#       input or a process left behind, 2 usage error. On SIGINT/SIGTERM it
#       kills the running example's process group and exits 130/143.
set -euo pipefail

REPO=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
ORB=${ORBSLAM3_DIR:-$REPO/third_party/src/orbslam3}
EUROC=${EUROC_DIR:-$REPO/datasets/euroc}
PY=${LEARN_SLAM_EVAL_PYTHON:-$REPO/.venv/bin/python}

RUNS=5
SEQS="MH_01_easy V1_02_medium"
MODES="mono stereo mono_inertial stereo_inertial"
TIMEOUT=900
OUT=$REPO/out/orbslam3_euroc

usage() { sed -n '/^# Usage:/,/^# Exit:/p' "$0" >&2; echo "error: $*" >&2; exit 2; }
die() { echo "ERROR: $*" >&2; exit 1; }

while (($#)); do
    case $1 in
        --runs)    [[ $# -ge 2 ]] || usage "$1 needs a value"; RUNS=$2; shift 2 ;;
        --seqs)    [[ $# -ge 2 ]] || usage "$1 needs a value"; SEQS=$2; shift 2 ;;
        --modes)   [[ $# -ge 2 ]] || usage "$1 needs a value"; MODES=$2; shift 2 ;;
        --timeout) [[ $# -ge 2 ]] || usage "$1 needs a value"; TIMEOUT=$2; shift 2 ;;
        --out)     [[ $# -ge 2 ]] || usage "$1 needs a value"; OUT=$2; shift 2 ;;
        *) usage "unknown argument '$1'" ;;
    esac
done
[[ $RUNS =~ ^[1-9][0-9]*$ ]] || usage "--runs must be a positive integer, got '$RUNS'"
[[ $TIMEOUT =~ ^[1-9][0-9]*$ ]] || usage "--timeout must be a positive integer, got '$TIMEOUT'"

# mode -> Examples/<dir>, binary, reference (cam0|body), alignment
declare -A DIR=([mono]=Monocular [stereo]=Stereo
                [mono_inertial]=Monocular-Inertial [stereo_inertial]=Stereo-Inertial)
declare -A EXE=([mono]=mono_euroc [stereo]=stereo_euroc
                [mono_inertial]=mono_inertial_euroc [stereo_inertial]=stereo_inertial_euroc)
declare -A REF=([mono]=cam0 [stereo]=cam0 [mono_inertial]=body [stereo_inertial]=body)
declare -A ALIGN=([mono]=sim3 [stereo]=se3 [mono_inertial]=se3 [stereo_inertial]=se3)
for m in $MODES; do [[ -n ${DIR[$m]:-} ]] || usage "unknown mode '$m' (known: ${!DIR[*]})"; done

# EuRoC sequence -> the name of ORB-SLAM3's timestamps file (MH_01_easy -> MH01)
times_name() {
    case $1 in
        MH_0[1-5]_*) local n=${1:3:2}; echo "MH$n" ;;
        V[12]_0[1-3]_*) echo "${1:0:2}${1:3:2}" ;;
        *) return 1 ;;
    esac
}
for s in $SEQS; do times_name "$s" >/dev/null || usage "unknown EuRoC sequence '$s'"; done

# ---- inputs -----------------------------------------------------------------
[[ -s $ORB/Vocabulary/ORBvoc.txt ]] \
    || die "no ORB-SLAM3 build at $ORB (Vocabulary/ORBvoc.txt missing); run scripts/setup_third_party.sh orbslam3"
for m in $MODES; do
    [[ -x $ORB/Examples/${DIR[$m]}/${EXE[$m]} ]] \
        || die "missing $ORB/Examples/${DIR[$m]}/${EXE[$m]}; run scripts/setup_third_party.sh orbslam3"
done
# A shared library the loader cannot find makes every run exit 127 at once;
# say it here, once. (Seen for real: Pangolin installed without RUNPATH.)
for m in $MODES; do
    exe=$ORB/Examples/${DIR[$m]}/${EXE[$m]}
    if ldd "$exe" 2>/dev/null | grep -q 'not found'; then
        die "$exe cannot load its shared libraries:
$(ldd "$exe" 2>/dev/null | grep 'not found')
  rebuild with scripts/setup_third_party.sh pangolin orbslam3"
    fi
done
for s in $SEQS; do
    [[ -s $EUROC/$s/mav0/state_groundtruth_estimate0/data.csv ]] \
        || die "EuRoC $s not found under $EUROC; run scripts/fetch_euroc.sh $s"
done
[[ -x $PY ]] || die "no Python for the evaluation at $PY; run scripts/setup_third_party.sh evo"

# ---- process-group bookkeeping (rule 8) ------------------------------------
PGID=        # process group of the example that is running now
ALL_PGIDS=() # every group started, checked once more at the end
kill_group() {  # pgid: TERM, short grace, then KILL whatever is still there
    local g=$1 i
    kill -0 -- "-$g" 2>/dev/null || return 0
    kill -TERM -- "-$g" 2>/dev/null || return 0
    for i in 1 2 3 4 5 6 7 8 9 10; do
        kill -0 -- "-$g" 2>/dev/null || return 0
        sleep 0.2
    done
    kill -KILL -- "-$g" 2>/dev/null || return 0
}
on_signal() {
    local code=$1
    trap - INT TERM
    if [[ -n $PGID ]]; then kill_group "$PGID"; fi
    echo "interrupted: killed the running example (process group ${PGID:-none})" >&2
    exit "$code"
}
trap 'on_signal 130' INT
trap 'on_signal 143' TERM
trap 'if [[ -n $PGID ]]; then kill_group "$PGID"; fi' EXIT

mkdir -p "$OUT"
# absolute: every run cd's into its own directory (the example writes
# f_traj.txt into its cwd), so a relative --out would point elsewhere there
OUT=$(cd "$OUT" && pwd)
{
    echo "{"
    echo "  \"date_utc\": \"$(date -u +%Y-%m-%dT%H:%M:%SZ)\","
    echo "  \"orbslam3_commit\": \"$(git -C "$ORB" rev-parse HEAD 2>/dev/null || printf unknown)\","
    echo "  \"nproc\": $(nproc),"
    echo "  \"runs\": $RUNS, \"timeout_s\": $TIMEOUT,"
    echo "  \"seqs\": \"$SEQS\", \"modes\": \"$MODES\""
    echo "}"
} > "$OUT/meta.json"

# ---- one run ----------------------------------------------------------------
run_one() {  # seq mode i
    local seq=$1 mode=$2 i=$3
    local d=$OUT/$seq/$mode/run$i
    local times=$ORB/Examples/${DIR[$mode]}/EuRoC_TimeStamps/$(times_name "$seq").txt
    local ref ref_format
    [[ -f $times ]] || die "missing ORB-SLAM3 timestamps file $times"
    rm -rf -- "${d:?}"
    mkdir -p "$d"
    if [[ ${REF[$mode]} == cam0 ]]; then
        ref=$OUT/$seq/gt_cam0.tum ref_format=tum
    else
        ref=$EUROC/$seq/mav0/state_groundtruth_estimate0/data.csv ref_format=euroc
    fi

    echo "[run] $seq $mode $i/$RUNS"
    local t0 t1 rc=0
    t0=$(date +%s.%N)
    # setsid: own process group, so everything the example starts can be
    # killed with one signal; timeout signals that whole group by itself.
    ( cd "$d" && exec env LEARN_SLAM_ORBSLAM3_VIEWER=0 setsid timeout -k 10 "$TIMEOUT" \
        "$ORB/Examples/${DIR[$mode]}/${EXE[$mode]}" "$ORB/Vocabulary/ORBvoc.txt" \
        "$ORB/Examples/${DIR[$mode]}/EuRoC.yaml" "$EUROC/$seq" "$times" traj \
        > "$d/orbslam3.log" 2>&1 ) &
    PGID=$!
    ALL_PGIDS+=("$PGID")
    wait "$PGID" || rc=$?
    t1=$(date +%s.%N)
    kill_group "$PGID"   # a child that outlived the example
    PGID=

    local status=ok traj=$d/f_traj.txt eval_rc=0 waited
    waited=$(awk -v a="$t0" -v b="$t1" 'BEGIN { printf "%d", b - a }')
    # timeout exits 124 after TERM, 137 after the KILL that follows; a 137
    # long before the time limit is something else (e.g. the OOM killer)
    if [[ $rc -eq 124 ]] || [[ $rc -eq 137 && $waited -ge $TIMEOUT ]]; then
        status=timeout
    elif [[ ! -s $traj ]]; then
        if [[ $rc -ne 0 ]]; then status=crash; else status=no_trajectory; fi
    else
        "$PY" "$REPO/tools/eval_traj.py" --est "$traj" --est-format orbslam3 \
            --ref "$ref" --ref-format "$ref_format" --align "${ALIGN[$mode]}" \
            --out-dir "$d" > "$d/eval.log" 2>&1 || eval_rc=$?
        if [[ $eval_rc -ne 0 ]]; then status=eval_failed
        elif [[ $rc -ne 0 ]]; then status=crash_after_save; fi
    fi
    local n_frames n_poses=0 n_maps
    n_frames=$(grep -c . "$times")
    if [[ -s $traj ]]; then n_poses=$(grep -c . "$traj"); fi
    n_maps=$(sed -n 's/^There are \([0-9]*\) maps in the atlas.*/\1/p' "$d/orbslam3.log" | tail -n 1)
    "$PY" - "$d" "$seq" "$mode" "$i" "$rc" "$status" "$t0" "$t1" "$n_frames" "$n_poses" \
        "${n_maps:-}" "${REF[$mode]}" "${ALIGN[$mode]}" <<'PY'
import json, sys
from pathlib import Path
d, seq, mode, i, rc, status, t0, t1, nf, npo, nmaps, ref, align = sys.argv[1:]
rec = {"seq": seq, "mode": mode, "run": int(i), "exit_code": int(rc), "status": status,
       "wall_s": round(float(t1) - float(t0), 2), "n_frames": int(nf), "n_poses": int(npo),
       "coverage": int(npo) / int(nf), "n_maps": int(nmaps) if nmaps else None,
       "reference": ref, "align": align}
m = Path(d) / "metrics.json"
if status in ("ok", "crash_after_save") and m.exists():
    met = json.loads(m.read_text())
    rec.update(ate_rmse_m=met["ate"]["rmse"], rpe_rmse_m=met["rpe"]["rmse"],
               scale=met["align_scale"], n_matched=met["n_matched"])
(Path(d) / "run.json").write_text(json.dumps(rec, indent=2) + "\n")
print(f"  -> {status}, exit {rc}, {rec['wall_s']} s, coverage {rec['coverage']:.3f}"
      + (f", ATE {rec['ate_rmse_m']:.4f} m" if "ate_rmse_m" in rec else ""))
PY
}

# ---- the batch --------------------------------------------------------------
for s in $SEQS; do
    for m in $MODES; do
        if [[ ${REF[$m]} == cam0 && ! -s $OUT/$s/gt_cam0.tum ]]; then
            mkdir -p "$OUT/$s"
            "$PY" "$REPO/tools/euroc_cam_gt.py" --mav0 "$EUROC/$s/mav0" --out "$OUT/$s/gt_cam0.tum"
        fi
        for ((i = 1; i <= RUNS; i++)); do run_one "$s" "$m" "$i"; done
    done
done

"$PY" "$REPO/tools/summarize_orbslam3.py" --out-dir "$OUT"

# ---- nothing may be left behind ---------------------------------------------
left=
for g in "${ALL_PGIDS[@]}"; do
    if pgrep -g "$g" >/dev/null 2>&1; then left+=" $g"; fi
done
if pgrep -f "$ORB/Examples/" >/dev/null 2>&1; then left+=" (ORB-SLAM3 example still running)"; fi
[[ -z $left ]] || die "processes left behind in process group(s):$left"
echo "pgrep: no process left behind"
echo "done: $OUT/summary.md"
