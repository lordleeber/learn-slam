#!/usr/bin/env bash
# run_openvins_euroc.sh — step-15: OpenVINS (stereo + IMU, no ROS) on EuRoC
# sequences, N runs each, every run evaluated against the ground truth; then
# summary.json and summary.md (tools/summarize_vio.py).
#
# Config: OpenVINS's own config/euroc_mav (OPENVINS_CONFIG). With --dt-s or
# --rot-deg, tools/perturb_openvins_config.py first writes a copy with that
# camera-IMU calibration error (or, --online-calib off, with that calibration
# fixed) to <out>/config_perturbed/ and every run uses
# it; the original stays the --true-config the runner measures against.
# Per run (out/<seq>/run<i>/):
#   1. build/vio/openvins_euroc in its own process group under `timeout`:
#      traj.tum (IMU in the world, IMU clock), openvins.json; its output
#      (OpenVINS prints on stdout) goes to runner.log;
#   2. tools/eval_traj.py --align se3 against the sequence's
#      state_groundtruth_estimate0/data.csv (the IMU's pose, as traj.tum):
#      eval/metrics.json;
#   3. run.json. status: ok | crash | timeout | no_init (ran, never
#      initialised: runner exit 3) | eval_failed.
# OpenVINS has no seed: the runs differ only by its own thread timing.
#
# Usage: scripts/run_openvins_euroc.sh [--runs N] [--seqs "SEQ ..."] [--dt-s DT]
#            [--rot-deg A] [--rot-axis x|y|z] [--online-calib on|off]
#            [--timeout SECONDS] [--out DIR]
#   defaults: --runs 5 --seqs "V1_01_easy V2_03_difficult" --dt-s 0 --rot-deg 0
#             --rot-axis x --online-calib on --timeout 1800 --out out/openvins_euroc
#   --online-calib off: OpenVINS keeps the (given) extrinsics and time offset
#   fixed instead of estimating them, to see what the online calibration buys.
#   --out must not hold an earlier batch: use a new one.
# Env: VIO_BUILD (default build/vio), EUROC_DIR (default datasets/euroc),
#      OPENVINS_CONFIG (default third_party/src/openvins/config/euroc_mav),
#      LEARN_SLAM_EVAL_PYTHON (default .venv/bin/python)
# Exit: 0 batch finished (failed runs are data, see summary), 1 missing input
#       or a process left behind, 2 usage error. On SIGINT/SIGTERM it kills
#       the running tool's process group and exits 130/143.
set -euo pipefail

REPO=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
BUILD=${VIO_BUILD:-$REPO/build/vio}
EUROC=${EUROC_DIR:-$REPO/datasets/euroc}
CONFIG=${OPENVINS_CONFIG:-$REPO/third_party/src/openvins/config/euroc_mav}
PY=${LEARN_SLAM_EVAL_PYTHON:-$REPO/.venv/bin/python}

RUNS=5
SEQS="V1_01_easy V2_03_difficult"
DT=0
ROT=0
AXIS=x
CALIB=on
TIMEOUT=1800
OUT=$REPO/out/openvins_euroc

usage() { sed -n '/^# Usage:/,/^# Exit:/p' "$0" >&2; echo "error: $*" >&2; exit 2; }
die() { echo "ERROR: $*" >&2; exit 1; }
posint() { [[ $1 =~ ^[1-9][0-9]{0,5}$ ]]; }
number() { [[ $1 =~ ^-?(0|[1-9][0-9]{0,3})(\.[0-9]{1,9})?$ ]]; }

while (($#)); do
    case $1 in
        --runs)     [[ $# -ge 2 ]] || usage "$1 needs a value"; RUNS=$2; shift 2 ;;
        --seqs)     [[ $# -ge 2 ]] || usage "$1 needs a value"; SEQS=$2; shift 2 ;;
        --dt-s)     [[ $# -ge 2 ]] || usage "$1 needs a value"; DT=$2; shift 2 ;;
        --rot-deg)  [[ $# -ge 2 ]] || usage "$1 needs a value"; ROT=$2; shift 2 ;;
        --rot-axis) [[ $# -ge 2 ]] || usage "$1 needs a value"; AXIS=$2; shift 2 ;;
        --online-calib) [[ $# -ge 2 ]] || usage "$1 needs a value"; CALIB=$2; shift 2 ;;
        --timeout)  [[ $# -ge 2 ]] || usage "$1 needs a value"; TIMEOUT=$2; shift 2 ;;
        --out)      [[ $# -ge 2 ]] || usage "$1 needs a value"; OUT=$2; shift 2 ;;
        *) usage "unknown argument '$1'" ;;
    esac
done
posint "$RUNS" || usage "--runs must be a positive integer, got '$RUNS'"
posint "$TIMEOUT" || usage "--timeout must be a positive integer, got '$TIMEOUT'"
number "$DT" || usage "--dt-s must be a decimal number, got '$DT'"
number "$ROT" || usage "--rot-deg must be a decimal number, got '$ROT'"
[[ $AXIS == x || $AXIS == y || $AXIS == z ]] || usage "--rot-axis must be x, y or z, got '$AXIS'"
[[ $CALIB == on || $CALIB == off ]] || usage "--online-calib must be on or off, got '$CALIB'"
[[ -n ${SEQS// /} ]] || usage "--seqs is empty"
for s in $SEQS; do [[ $s =~ ^[A-Za-z0-9_]+$ ]] || usage "a sequence name is letters, digits and _, got '$s'"; done

# ---- inputs -----------------------------------------------------------------
[[ -x $BUILD/openvins_euroc ]] || die "missing $BUILD/openvins_euroc; run scripts/build_vio.sh"
[[ -s $CONFIG/estimator_config.yaml ]] || die "no OpenVINS config at $CONFIG; run scripts/setup_third_party.sh openvins"
for s in $SEQS; do
    for f in state_groundtruth_estimate0/data.csv imu0/data.csv cam0/data.csv cam1/data.csv; do
        [[ -s $EUROC/$s/mav0/$f ]] || die "EuRoC $s: $f not found under $EUROC; run scripts/fetch_euroc.sh $s"
    done
done
[[ -x $PY ]] || die "no Python for the evaluation at $PY; run scripts/setup_third_party.sh evo"

# ---- process-group bookkeeping (as run_loop_euroc.sh) -------------------------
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
TRUE_CFG=$CONFIG/estimator_config.yaml
USE_CFG=$TRUE_CFG
if [[ $DT != 0 || $ROT != 0 || $CALIB == off ]]; then
    rm -rf -- "${OUT:?}/config_perturbed"
    args=(--src "$CONFIG" --out "$OUT/config_perturbed" --online-calib "$CALIB")
    # only the errors asked for: --dt-s 0 would still rewrite the time offset
    if [[ $DT != 0 ]]; then args+=(--dt-s "$DT"); fi
    if [[ $ROT != 0 ]]; then args+=(--rot-deg "$ROT" --rot-axis "$AXIS"); fi
    "$PY" "$REPO/tools/perturb_openvins_config.py" "${args[@]}" > /dev/null || die "could not write the perturbed config"
    USE_CFG=$OUT/config_perturbed/estimator_config.yaml
fi
REPO_COMMIT=$(git -C "$REPO" rev-parse HEAD 2>/dev/null || printf unknown)
REPO_DIRTY=$(if git -C "$REPO" diff --quiet HEAD -- vio scripts tools 2>/dev/null; then printf false; else printf true; fi)
OV_COMMIT=$(git -C "$REPO/third_party/src/openvins" rev-parse HEAD 2>/dev/null || printf unknown)
# json.dumps, not echo: a path may hold any character
"$PY" - "$OUT/meta.json" "$REPO_COMMIT" "$REPO_DIRTY" "$OV_COMMIT" "$(nproc)" "$RUNS" "$TIMEOUT" "$SEQS" \
    "$USE_CFG" "$TRUE_CFG" "$DT" "$ROT" "$AXIS" "$CALIB" <<'PY'
import datetime, json, sys
(out, commit, dirty, ov, nproc, runs, timeout, seqs, cfg, true_cfg, dt, rot, axis, calib) = sys.argv[1:]
num = lambda x: int(x) if float(x) == int(float(x)) else float(x)
meta = {"date_utc": datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "repo_commit": commit, "repo_dirty": dirty == "true", "openvins_commit": ov, "nproc": int(nproc),
        "runs": int(runs), "timeout_s": int(timeout), "seqs": seqs, "config": cfg, "true_config": true_cfg,
        "dt_s": num(dt), "rot_deg": num(rot), "rot_axis": axis, "online_calib": calib, "align": "se3"}
open(out, "w").write(json.dumps(meta, indent=2) + "\n")
PY

run_one() {  # seq i
    local seq=$1 i=$2 d=$OUT/$1/run$2 rc=0 status=ok t0 t1 wall
    mkdir -p "$d"
    echo "[run] $seq $i/$RUNS"
    t0=$(date +%s.%N)
    supervised "$BUILD/openvins_euroc" --config "$USE_CFG" --true-config "$TRUE_CFG" --seq "$EUROC/$seq" \
        --out-dir "$d" > "$d/runner.log" 2>&1 || rc=$?
    t1=$(date +%s.%N)
    wall=$(awk -v a="$t0" -v b="$t1" 'BEGIN { printf "%.2f", b - a }')
    # 124: timeout's own code; 137 (SIGKILL) only counts as a timeout when the
    # run did last that long (timeout -k kills after TERM): the OOM killer or
    # a kill -9 from outside is a crash
    if [[ $rc -eq 124 ]] || [[ $rc -eq 137 && $(awk -v w="$wall" -v t="$TIMEOUT" 'BEGIN { print (w >= t) }') == 1 ]]; then
        status=timeout
    elif [[ $rc -eq 3 ]]; then status=no_init
    elif [[ $rc -ne 0 ]]; then status=crash
    else
        "$PY" "$REPO/tools/eval_traj.py" --est "$d/traj.tum" --est-format tum \
            --ref "$EUROC/$seq/mav0/state_groundtruth_estimate0/data.csv" --ref-format euroc --align se3 \
            --out-dir "$d/eval" > "$d/eval.log" 2>&1 || status=eval_failed
    fi
    "$PY" - "$d" "$seq" "$i" "$rc" "$status" "$wall" <<'PY'
import json, sys
from pathlib import Path
d, seq, i, rc, status, wall = sys.argv[1:]
d = Path(d)
rec = {"seq": seq, "run": int(i), "exit_code": int(rc), "status": status, "wall_s": float(wall), "align": "se3"}
def load(p):
    try:
        return json.loads((d / p).read_text())
    except (OSError, ValueError):
        return None
r, ev = load("openvins.json"), load("eval/metrics.json")
if r and status in ("ok", "eval_failed"):
    rec.update(frames=r.get("frames"), fed=r.get("fed"), poses=r.get("poses"), init_after_s=r.get("init_after_s"),
               ms_per_frame_median=r["ms_per_frame"]["median"], ms_per_frame_mean=r["ms_per_frame"]["mean"],
               ms_per_frame_max=r["ms_per_frame"]["max"], runner_total_s=r.get("total_s"),
               ms_per_frame_initialized_median=(r.get("ms_per_frame_initialized") or {}).get("median"),
               ms_per_frame_initialized_mean=(r.get("ms_per_frame_initialized") or {}).get("mean"))
    vt = r.get("vs_true") or {}
    rec.update(dt_config_err_s=vt.get("dt_config_err_s"), dt_end_err_s=vt.get("dt_end_err_s"),
               rot_config_err_deg=max((vt[k] for k in ("cam0_rot_config_err_deg", "cam1_rot_config_err_deg") if k in vt), default=None),
               rot_end_err_deg=max((vt[k] for k in ("cam0_rot_end_err_deg", "cam1_rot_end_err_deg") if k in vt), default=None))
if ev and status == "ok":
    rec.update(ate_m=ev["ate"]["rmse"], ate_max_m=ev["ate"]["max"], rpe_m=ev["rpe"]["rmse"], matched=ev["n_matched"])
(d / "run.json").write_text(json.dumps(rec, indent=2) + "\n")
ate = rec.get("ate_m")
print(f"  -> {status}, exit {rc}, {wall} s" + (f", ATE (SE(3)) {ate:.4f} m" if ate is not None else ""))
PY
}

for s in $SEQS; do
    for ((i = 1; i <= RUNS; i++)); do run_one "$s" "$i"; done
done
"$PY" "$REPO/tools/summarize_vio.py" --batch "$OUT"
if ((${#LEFT[@]})); then die "process group(s) left behind: ${LEFT[*]}"; fi
echo "done: $OUT/summary.md"
