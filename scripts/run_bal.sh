#!/usr/bin/env bash
# run_bal.sh — step-7: solve a BAL problem with Ceres (optim/bal_solve) and keep
# the result: mean reprojection error before and after, and the time of every
# run for each linear solver.
#
# The file must have a line in scripts/bal.sha256 (checked before anything
# runs); by default it is problem-16-22106-pre.txt from the Ceres source.
# Usage: scripts/run_bal.sh [OUTDIR]          (default out/bal/<UTC time>)
# Env:   BAL_FILE     (default third_party/src/ceres/data/problem-16-22106-pre.txt)
#        BAL_SOLVERS  (default "DENSE_SCHUR SPARSE_SCHUR")
#        BAL_THREADS  (default 1)    BAL_REPEAT (default 5)
#        BAL_SHA256_FILE (default scripts/bal.sha256)
#        OPTIM_BUILD  (default build/optim; built by scripts/build_optim.sh)
# Writes OUTDIR/result.json and OUTDIR/sha256.txt; exit 0 only when every
# solver finished and the JSON parses.
set -euo pipefail
REPO=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
FILE=${BAL_FILE:-$REPO/third_party/src/ceres/data/problem-16-22106-pre.txt}
SUMS=${BAL_SHA256_FILE:-$REPO/scripts/bal.sha256}
BUILD=${OPTIM_BUILD:-$REPO/build/optim}
read -r -a SOLVERS <<< "${BAL_SOLVERS:-DENSE_SCHUR SPARSE_SCHUR}"
THREADS=${BAL_THREADS:-1}
REPEAT=${BAL_REPEAT:-5}
die() { echo "ERROR: $*" >&2; exit 1; }
[[ $# -le 1 ]] || { echo "usage: scripts/run_bal.sh [OUTDIR]" >&2; exit 2; }
case ${1:-} in -*) echo "usage: scripts/run_bal.sh [OUTDIR]" >&2; exit 2 ;; esac
OUT=${1:-$REPO/out/bal/$(date -u +%Y%m%dT%H%M%SZ)}
[[ ${#SOLVERS[@]} -gt 0 ]] || die "BAL_SOLVERS is empty"
[[ -x $BUILD/bal_solve ]] || die "$BUILD/bal_solve not found; run scripts/build_optim.sh"
[[ -f $FILE ]] || die "$FILE not found; run scripts/setup_third_party.sh ceres (or set BAL_FILE)"
name=$(basename "$FILE")
want=$(awk -v n="$name" '!/^#/ && $2 == n {print $1}' "$SUMS")
[[ -n $want ]] || die "no SHA-256 for $name in $SUMS"
got=$(sha256sum "$FILE" | awk '{print $1}')
[[ $got == "$want" ]] || die "SHA-256 mismatch for $FILE: got $got, expected $want"
mkdir -p "$OUT"
echo "$got  $name" > "$OUT/sha256.txt"
args=(--input "$FILE" --threads "$THREADS" --repeat "$REPEAT")
for s in "${SOLVERS[@]}"; do args+=(--solver "$s"); done
"$BUILD/bal_solve" "${args[@]}" > "$OUT/result.json.tmp" || die "bal_solve failed (exit $?)"
python3 -c 'import json,sys; json.load(open(sys.argv[1]))' "$OUT/result.json.tmp" || die "bal_solve wrote no valid JSON"
mv "$OUT/result.json.tmp" "$OUT/result.json"
python3 - "$OUT/result.json" <<'PY'
import json, sys
r = json.load(open(sys.argv[1]))
print(f"{r['num_cameras']} cameras, {r['num_points']} points, {r['num_observations']} observations; "
      f"threads {r['threads']}, {r['repeat']} runs each")
for name, s in r["solvers"].items():
    run = s["runs"][0]
    b, a = run["before"]["mean"], run["after"]["mean"]
    # an exact problem ends at 0: no ratio to print (self-review)
    ratio = f"{b / a:.1f}x" if a > 0 else "after = 0"
    print(f"{name:24s} mean reprojection {b:.4f} -> {a:.4f} px "
          f"({ratio}), {run['iterations']} iterations, "
          f"{run['termination']}; total median {s['median_total_s']:.3f} s "
          f"(min {s['min_total_s']:.3f}), linear solver median {s['median_linear_solver_s']:.3f} s")
PY
echo "wrote $OUT/result.json"
