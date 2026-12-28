#!/usr/bin/env bash
# run_loop_euroc.sh — step-14: loop closing on one EuRoC sequence and
# relocalisation of another in its map, N runs per front end, each run
# evaluated against the ground truth; then summary.json and summary.md.
#
# Per run (out/<frontend>/run<i>/):
#   1. build/loop/loop_run --seed i (stereo VO with step-13's local BA,
#      bag-of-words loops at the keyframes, pose graph at the end) on --seq,
#      in its own process group under `timeout`: traj_vo.tum, traj_loop.tum,
#      keyframes_*.tum, loops.csv, map.bin, loop.json;
#   2. tools/eval_traj.py (SE(3)) on traj_vo.tum and traj_loop.tum against the
#      rectified cam0 ground truth (tools/euroc_cam_gt.py --rectify-with cam1):
#      eval_vo/, eval_loop/;
#   3. tools/loop_eval.py: loop precision and recall (loop_eval.json);
#   4. build/loop/reloc_run with this run's map.bin on --reloc-seq, every
#      --reloc-every-th frame (reloc/), then tools/reloc_eval.py against the
#      second sequence's ground truth, which must share the first one's frame
#      (EuRoC's machine hall sequences do): reloc_eval.json;
#   5. run.json. status: ok | crash | timeout | eval_failed.
#
# Usage: scripts/run_loop_euroc.sh [--runs N] [--seq SEQ] [--reloc-seq SEQ]
#            [--frontends "orb klt"] [--ba-window W] [--ba-max-frames N]
#            [--reloc-every N] [--timeout SECONDS] [--out DIR]
#   defaults: --runs 5 --seq MH_01_easy --reloc-seq MH_02_easy --frontends "orb klt"
#             --ba-window 3 --ba-max-frames 30 --reloc-every 10 --timeout 1800
#             --out out/loop_euroc
#   --out must not hold an earlier batch: use a new one.
# Env: LOOP_BUILD (default build/loop), EUROC_DIR (default datasets/euroc),
#      LOOP_VOCAB (default third_party/src/orbslam3/Vocabulary/ORBvoc.txt),
#      LEARN_SLAM_EVAL_PYTHON (default .venv/bin/python)
# Exit: 0 batch finished (failed runs are data, see summary), 1 missing input
#       or a process left behind, 2 usage error. On SIGINT/SIGTERM it kills
#       the running tool's process group and exits 130/143.
set -euo pipefail

REPO=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
BUILD=${LOOP_BUILD:-$REPO/build/loop}
EUROC=${EUROC_DIR:-$REPO/datasets/euroc}
VOCAB=${LOOP_VOCAB:-$REPO/third_party/src/orbslam3/Vocabulary/ORBvoc.txt}
PY=${LEARN_SLAM_EVAL_PYTHON:-$REPO/.venv/bin/python}

RUNS=5
SEQ=MH_01_easy
RSEQ=MH_02_easy
FRONTENDS="orb klt"
BA_WINDOW=3
BA_MAX_FRAMES=30
EVERY=10
TIMEOUT=1800
OUT=$REPO/out/loop_euroc

usage() { sed -n '/^# Usage:/,/^# Exit:/p' "$0" >&2; echo "error: $*" >&2; exit 2; }
die() { echo "ERROR: $*" >&2; exit 1; }
posint() { [[ $1 =~ ^[1-9][0-9]{0,5}$ ]]; }
natint() { [[ $1 =~ ^(0|[1-9][0-9]{0,5})$ ]]; }

while (($#)); do
    case $1 in
        --runs)          [[ $# -ge 2 ]] || usage "$1 needs a value"; RUNS=$2; shift 2 ;;
        --seq)           [[ $# -ge 2 ]] || usage "$1 needs a value"; SEQ=$2; shift 2 ;;
        --reloc-seq)     [[ $# -ge 2 ]] || usage "$1 needs a value"; RSEQ=$2; shift 2 ;;
        --frontends)     [[ $# -ge 2 ]] || usage "$1 needs a value"; FRONTENDS=$2; shift 2 ;;
        --ba-window)     [[ $# -ge 2 ]] || usage "$1 needs a value"; BA_WINDOW=$2; shift 2 ;;
        --ba-max-frames) [[ $# -ge 2 ]] || usage "$1 needs a value"; BA_MAX_FRAMES=$2; shift 2 ;;
        --reloc-every)   [[ $# -ge 2 ]] || usage "$1 needs a value"; EVERY=$2; shift 2 ;;
        --timeout)       [[ $# -ge 2 ]] || usage "$1 needs a value"; TIMEOUT=$2; shift 2 ;;
        --out)           [[ $# -ge 2 ]] || usage "$1 needs a value"; OUT=$2; shift 2 ;;
        *) usage "unknown argument '$1'" ;;
    esac
done
posint "$RUNS" || usage "--runs must be a positive integer, got '$RUNS'"
posint "$TIMEOUT" || usage "--timeout must be a positive integer, got '$TIMEOUT'"
posint "$EVERY" || usage "--reloc-every must be a positive integer, got '$EVERY'"
natint "$BA_WINDOW" && [[ $BA_WINDOW -le 100 ]] || usage "--ba-window must be an integer 0..100, got '$BA_WINDOW'"
natint "$BA_MAX_FRAMES" && [[ $BA_MAX_FRAMES -le 100000 ]] ||
    usage "--ba-max-frames must be an integer 0..100000, got '$BA_MAX_FRAMES'"
[[ -n ${FRONTENDS// /} ]] || usage "--frontends is empty"
for f in $FRONTENDS; do [[ $f == orb || $f == klt ]] || usage "unknown front end '$f' (known: orb klt)"; done
[[ $SEQ =~ ^[A-Za-z0-9_]+$ && $RSEQ =~ ^[A-Za-z0-9_]+$ ]] || usage "a sequence name is letters, digits and _"

# ---- inputs -----------------------------------------------------------------
for b in loop_run reloc_run; do [[ -x $BUILD/$b ]] || die "missing $BUILD/$b; run scripts/build_loop.sh"; done
[[ -s $VOCAB ]] || die "no vocabulary at $VOCAB; run scripts/setup_third_party.sh orbslam3"
for s in "$SEQ" "$RSEQ"; do
    for f in state_groundtruth_estimate0/data.csv cam0/data.csv cam0/sensor.yaml cam1/data.csv cam1/sensor.yaml; do
        [[ -s $EUROC/$s/mav0/$f ]] || die "EuRoC $s: $f not found under $EUROC; run scripts/fetch_euroc.sh $s"
    done
done
[[ -x $PY ]] || die "no Python for the evaluation at $PY; run scripts/setup_third_party.sh evo"

# ---- process-group bookkeeping (as run_vo_euroc.sh) ---------------------------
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
    trap - INT TERM
    if [[ -n $PGID ]]; then kill_group "$PGID"; fi
    echo "interrupted: killed the running tool (process group ${PGID:-none})" >&2
    exit "$1"
}
trap 'on_signal 130' INT
trap 'on_signal 143' TERM
trap 'if [[ -n $PGID ]]; then kill_group "$PGID"; fi' EXIT
# run "$@" in its own process group under timeout; returns its exit code
supervised() {
    local rc=0
    ( exec setsid timeout -k 10 "$TIMEOUT" "$@" ) &
    PGID=$!
    wait "$PGID" || rc=$?
    kill_group "$PGID" || LEFT+=("$PGID")
    PGID=
    return "$rc"
}

if [[ -d $OUT ]] && [[ -n $(find "$OUT" -name run.json -print -quit) ]]; then
    die "$OUT already holds an earlier batch; give a new --out"
fi
mkdir -p "$OUT"
OUT=$(cd "$OUT" && pwd)
{
    echo "{"
    echo "  \"date_utc\": \"$(date -u +%Y-%m-%dT%H:%M:%SZ)\","
    echo "  \"repo_commit\": \"$(git -C "$REPO" rev-parse HEAD 2>/dev/null || printf unknown)\","
    echo "  \"repo_dirty\": $(if git -C "$REPO" diff --quiet HEAD -- loop vo vision 2>/dev/null; then printf false; else printf true; fi),"
    echo "  \"nproc\": $(nproc), \"runs\": $RUNS, \"timeout_s\": $TIMEOUT,"
    echo "  \"seq\": \"$SEQ\", \"reloc_seq\": \"$RSEQ\", \"frontends\": \"$FRONTENDS\","
    echo "  \"ba_window\": $BA_WINDOW, \"ba_max_frames\": $BA_MAX_FRAMES, \"reloc_every\": $EVERY"
    echo "}"
} > "$OUT/meta.json"
for s in "$SEQ" "$RSEQ"; do
    "$PY" "$REPO/tools/euroc_cam_gt.py" --mav0 "$EUROC/$s/mav0" --rectify-with cam1 --out "$OUT/gt_$s.tum" > /dev/null
done
RSTART=$(awk -F, '!/^#/ { printf "%d.%09d\n", $1 / 1e9, $1 % 1000000000; exit }' "$EUROC/$RSEQ/mav0/cam0/data.csv")

run_one() {  # frontend i
    local fe=$1 i=$2 d=$OUT/$1/run$2 rc=0 rrc=0 status=ok t0 t1
    mkdir -p "$d"
    echo "[run] $fe $i/$RUNS"
    t0=$(date +%s.%N)
    supervised "$BUILD/loop_run" --seq "$EUROC/$SEQ" --frontend "$fe" --vocab "$VOCAB" --out-dir "$d" \
        --seed "$i" --ba-window "$BA_WINDOW" --ba-max-frames "$BA_MAX_FRAMES" > "$d/loop.json" 2> "$d/loop.log" || rc=$?
    t1=$(date +%s.%N)
    local wall
    wall=$(awk -v a="$t0" -v b="$t1" 'BEGIN { printf "%.2f", b - a }')
    if [[ $rc -eq 124 || $rc -eq 137 ]]; then status=timeout
    elif [[ $rc -ne 0 ]]; then status=crash
    else
        { "$PY" "$REPO/tools/eval_traj.py" --est "$d/traj_vo.tum" --est-format tum --ref "$OUT/gt_$SEQ.tum" \
              --ref-format tum --align se3 --out-dir "$d/eval_vo" &&
          "$PY" "$REPO/tools/eval_traj.py" --est "$d/traj_loop.tum" --est-format tum --ref "$OUT/gt_$SEQ.tum" \
              --ref-format tum --align se3 --out-dir "$d/eval_loop" &&
          "$PY" "$REPO/tools/loop_eval.py" --loops "$d/loops.csv" --keyframes "$d/keyframes_vo.tum" \
              --gt "$OUT/gt_$SEQ.tum" --min-gap-s 20 --out "$d/loop_eval.json"; } > "$d/eval.log" 2>&1 || status=eval_failed
        if [[ $status == ok ]]; then
            supervised "$BUILD/reloc_run" --map "$d/map.bin" --seq "$EUROC/$RSEQ" --vocab "$VOCAB" \
                --out-dir "$d/reloc" --every "$EVERY" > "$d/reloc.json" 2> "$d/reloc.log" || rrc=$?
            if [[ $rrc -ne 0 ]]; then status=crash
            else
                "$PY" "$REPO/tools/reloc_eval.py" --reloc "$d/reloc/reloc.tum" --map-traj "$d/traj_loop.tum" \
                    --map-gt "$OUT/gt_$SEQ.tum" --gt "$OUT/gt_$RSEQ.tum" --seq-start-t "$RSTART" \
                    --out "$d/reloc_eval.json" >> "$d/eval.log" 2>&1 || status=eval_failed
            fi
        fi
    fi
    "$PY" - "$d" "$fe" "$i" "$rc" "$status" "$wall" <<'PY'
import json, sys
from pathlib import Path
d, fe, i, rc, status, wall = sys.argv[1:]
d = Path(d)
rec = {"frontend": fe, "run": int(i), "seed": int(i), "exit_code": int(rc), "status": status, "wall_s": float(wall)}
def load(p):
    try:
        return json.loads((d / p).read_text())
    except (OSError, ValueError):
        return None
lp, ev, el, le, rl, re = (load(p) for p in ("loop.json", "eval_vo/metrics.json", "eval_loop/metrics.json",
                                             "loop_eval.json", "reloc.json", "reloc_eval.json"))
if lp:
    rec.update(frames=lp["frames"], lost=lp["lost"], keyframes=lp["keyframes"], loops=lp["loops"],
               vocab_load_ms=lp["vocab_load_ms"], loop_ms_per_keyframe_median=lp["loop_ms_per_keyframe"]["median"],
               vo_ms_per_frame_mean=lp["vo_ms_per_frame"]["mean"], graph_ms=lp["graph"]["ms"])
if ev and el:
    rec.update(ate_vo_m=ev["ate"]["rmse"], ate_loop_m=el["ate"]["rmse"], rpe_vo_m=ev["rpe"]["rmse"],
               rpe_loop_m=el["rpe"]["rmse"])
if le:
    rec.update(loops_checkable=le["loops"] - le["unverifiable"], loops_correct=le["correct"], precision=le["precision"],
               opportunities=le["opportunities"], recall=le["recall"],
               worst_loop_trans_err_m=max((p["trans_err_m"] for p in le["per_loop"] if p["correct"] is not None), default=None),
               worst_loop_rot_err_deg=max((p["rot_err_deg"] for p in le["per_loop"] if p["correct"] is not None), default=None))
if rl and re:
    rec.update(reloc_tried=rl["tried"], reloc_ok=rl["ok"], reloc_good=re["good"], reloc_first_good_after_s=re["first_good_after_s"],
               reloc_first_ok_wall_s=rl["first_ok_wall_s"], reloc_ms_per_query_median=rl["ms_per_query"]["median"],
               reloc_pos_err_median_m=(re["pos_err_m"] or {}).get("median"), reloc_pos_err_max_m=(re["pos_err_m"] or {}).get("max"))
(d / "run.json").write_text(json.dumps(rec, indent=2) + "\n")
print(f"  -> {status}, ATE vo {rec.get('ate_vo_m', float('nan')):.4f} m, loop {rec.get('ate_loop_m', float('nan')):.4f} m, "
      f"loops {rec.get('loops')}, precision {rec.get('precision')}, reloc good {rec.get('reloc_good')}/{rec.get('reloc_tried')}")
PY
}

for f in $FRONTENDS; do
    for ((i = 1; i <= RUNS; i++)); do run_one "$f" "$i"; done
done

"$PY" - "$OUT" <<'PY'
import json, statistics, sys
from pathlib import Path
out = Path(sys.argv[1])
meta = json.loads((out / "meta.json").read_text())
def stat(v):
    v = [x for x in v if x is not None]
    return None if not v else {"median": statistics.median(v), "min": min(v), "max": max(v), "n": len(v)}
combos = []
for fe in meta["frontends"].split():
    rs = [json.loads(p.read_text()) for p in sorted((out / fe).glob("run*/run.json"), key=lambda p: int(p.parent.name[3:]))]
    ok = [r for r in rs if r["status"] == "ok"]
    g = lambda k: [r.get(k) for r in ok]
    checkable = sum(r.get("loops_checkable") or 0 for r in ok)
    correct = sum(r.get("loops_correct") or 0 for r in ok)
    combos.append({"frontend": fe, "runs": len(rs), "ok": len(ok),
                   "statuses": {s: sum(r["status"] == s for r in rs) for s in sorted({r["status"] for r in rs})},
                   "ate_vo_m": stat(g("ate_vo_m")), "ate_loop_m": stat(g("ate_loop_m")),
                   "ate_ratio": stat([r["ate_loop_m"] / r["ate_vo_m"] for r in ok if r.get("ate_vo_m")]),
                   "loops": stat(g("loops")), "loops_checkable_total": checkable, "loops_correct_total": correct,
                   "precision_all": (correct / checkable if checkable else None), "recall": stat(g("recall")),
                   "worst_loop_trans_err_m": max((x for x in g("worst_loop_trans_err_m") if x is not None), default=None),
                   "worst_loop_rot_err_deg": max((x for x in g("worst_loop_rot_err_deg") if x is not None), default=None),
                   "reloc_good_fraction": stat([r["reloc_good"] / r["reloc_tried"] for r in ok if r.get("reloc_tried")]),
                   "reloc_first_good_after_s": stat(g("reloc_first_good_after_s")),
                   "reloc_first_ok_wall_s": stat(g("reloc_first_ok_wall_s")),
                   "reloc_ms_per_query": stat(g("reloc_ms_per_query_median")),
                   "reloc_pos_err_median_m": stat(g("reloc_pos_err_median_m")),
                   "reloc_pos_err_max_m": max((x for x in g("reloc_pos_err_max_m") if x is not None), default=None),
                   "loop_ms_per_keyframe": stat(g("loop_ms_per_keyframe_median")), "vocab_load_ms": stat(g("vocab_load_ms"))})
(out / "summary.json").write_text(json.dumps({"meta": meta, "combos": combos}, indent=2) + "\n")
f = lambda s, k="median", fmt="{:.4f}": "—" if s is None else fmt.format(s[k])
lines = [f"{meta['seq']} loops, relocalisation in {meta['reloc_seq']} (every {meta['reloc_every']}th frame), "
         f"BA window {meta['ba_window']} max {meta['ba_max_frames']}", "",
         "| front end | runs ok | ATE VO median (min–max) [m] | ATE after loops median (min–max) [m] | ratio median | loops median "
         "| precision (all runs) | recall median | reloc good median | first good reloc [s of seq] | reloc ms/query |",
         "|---|---|---|---|---|---|---|---|---|---|---|"]
for c in combos:
    lines.append(f"| {c['frontend']} | {c['ok']}/{c['runs']} | {f(c['ate_vo_m'])} ({f(c['ate_vo_m'],'min')}–{f(c['ate_vo_m'],'max')}) "
                 f"| {f(c['ate_loop_m'])} ({f(c['ate_loop_m'],'min')}–{f(c['ate_loop_m'],'max')}) | {f(c['ate_ratio'], fmt='{:.3f}')} "
                 f"| {f(c['loops'], fmt='{:g}')} | {c['loops_correct_total']}/{c['loops_checkable_total']} "
                 f"| {f(c['recall'], fmt='{:.3f}')} | {f(c['reloc_good_fraction'], fmt='{:.3f}')} "
                 f"| {f(c['reloc_first_good_after_s'], fmt='{:.2f}')} | {f(c['reloc_ms_per_query'], fmt='{:.1f}')} |")
(out / "summary.md").write_text("\n".join(lines) + "\n")
print("\n".join(lines))
PY
if ((${#LEFT[@]})); then die "process group(s) left behind: ${LEFT[*]}"; fi
echo "done: $OUT/summary.md"
