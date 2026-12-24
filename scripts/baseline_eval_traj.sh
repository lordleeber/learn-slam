#!/usr/bin/env bash
# baseline_eval_traj.sh — characterise tools/eval_traj.py on real ground truth
# (ROADMAP step-1 acceptance). Prints a Markdown section for docs/baseline.md.
#
# Cases (all against the unmodified ground truth):
#   A. ground truth vs itself, --align se3                 -> expect ~0
#   B. +N(0, 0.05^2) per axis, seeds 0..9, --align se3     -> expect ~5*sqrt(3) cm
#      plus seed 0 a second time                           -> must be identical
#   C. rotate 30 deg about z and scale 2:
#        --align se3  -> large (SE(3) cannot undo a scale)
#        --align sim3 -> < 1 mm, recovered scale 0.5
#
# Usage: scripts/baseline_eval_traj.sh [GT_CSV] [WORK_DIR]
#   GT_CSV   default datasets/euroc/MH_01_easy/mav0/state_groundtruth_estimate0/data.csv
#   WORK_DIR default a new temporary directory (removed on exit)
# Env: PYTHON (default <repo>/.venv/bin/python, created by setup_third_party.sh)
set -euo pipefail

REPO=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
PY=${PYTHON:-$REPO/.venv/bin/python}
GT=${1:-$REPO/datasets/euroc/MH_01_easy/mav0/state_groundtruth_estimate0/data.csv}
[[ -x $PY ]] || { echo "ERROR: $PY not found; run scripts/setup_third_party.sh first" >&2; exit 1; }
[[ -f $GT ]] || { echo "ERROR: ground truth $GT not found; run scripts/fetch_euroc.sh first" >&2; exit 1; }

if [[ -n ${2:-} ]]; then
    WORK=$2
    mkdir -p "$WORK"
else
    WORK=$(mktemp -d)
    trap 'rm -rf -- "$WORK"' EXIT
fi

perturb() { "$PY" "$REPO/tools/perturb_traj.py" --ref "$GT" --ref-format euroc "$@"; }
ate() {  # est align -> "rmse scale"
    "$PY" "$REPO/tools/eval_traj.py" --est "$1" --est-format "$3" --ref "$GT" \
        --ref-format euroc --align "$2" \
      | "$PY" -c 'import json, sys
d = json.load(sys.stdin)
print("%.6f %.6f %d" % (d["ate"]["rmse"], d["align_scale"], d["n_matched"]))'
}
# Results are captured with $(...) rather than < <(...): under set -e a
# failing command substitution stops the script, a process substitution
# would not.

out=$(ate "$GT" se3 euroc); read -r a_rmse _ a_n <<< "$out"

seeds=()
for s in 0 1 2 3 4 5 6 7 8 9; do
    perturb --out "$WORK/noise_$s.tum" --noise-sigma 0.05 --seed "$s"
    out=$(ate "$WORK/noise_$s.tum" se3 tum); read -r r _ _ <<< "$out"
    seeds+=("$r")
done
perturb --out "$WORK/noise_0_again.tum" --noise-sigma 0.05 --seed 0
out=$(ate "$WORK/noise_0_again.tum" se3 tum); read -r again _ _ <<< "$out"
if cmp -s "$WORK/noise_0.tum" "$WORK/noise_0_again.tum"; then same_file=yes; else same_file=no; fi

perturb --out "$WORK/sim.tum" --rotate-deg 30 --scale 2
out=$(ate "$WORK/sim.tum" se3 tum); read -r c_se3 c_se3_s _ <<< "$out"
out=$(ate "$WORK/sim.tum" sim3 tum); read -r c_sim3 c_sim3_s _ <<< "$out"

summary=$(printf '%s\n' "${seeds[@]}" | "$PY" -c '
import statistics, sys
v = [float(x) for x in sys.stdin]
print(f"{statistics.median(v):.6f} {min(v):.6f} {max(v):.6f}")')
read -r med mn mx <<< "$summary"
evo_v=$("$PY" -c 'import evo; print(evo.__version__)')

echo "#### eval_traj.py 特性化（scripts/baseline_eval_traj.sh，$(date -u '+%Y-%m-%d %H:%M UTC')）"
echo
echo "- 真值：\`${GT#"$REPO"/}\`（sha256 \`$(sha256sum "$GT" | cut -c1-16)…\`，$a_n 筆）"
echo "- evo $evo_v，tools 在 commit \`$(git -C "$REPO" rev-parse --short HEAD)\`"
echo
echo "| 情境 | 對齊 | ATE RMSE [m] | 備註 |"
echo "|---|---|---|---|"
echo "| A. 真值對自己 | se3 | $a_rmse | 期望 0 |"
for s in "${!seeds[@]}"; do
    echo "| B. σ=5 cm 每軸，seed $s | se3 | ${seeds[$s]} | |"
done
echo "| B. seed 0 再跑一次 | se3 | $again | 檔案逐 byte 相同：$same_file |"
echo "| C. 旋轉 30°（z 軸）＋縮放 2 倍 | se3 | $c_se3 | 對齊比例 $c_se3_s |"
echo "| C. 旋轉 30°（z 軸）＋縮放 2 倍 | sim3 | $c_sim3 | 對齊比例 $c_sim3_s（期望 0.5） |"
echo
echo "B 的 10 個種子：中位數 $med m，最小 $mn m，最大 $mx m；理論值 0.05·√3 = 0.086603 m。"
