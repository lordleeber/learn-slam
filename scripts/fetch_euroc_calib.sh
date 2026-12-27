#!/usr/bin/env bash
# fetch_euroc_calib.sh — download one EuRoC camera calibration sequence and
# check it (ROADMAP step-9).
#
# Source (2026-12): the ETH Research Collection, DOI 10.3929/ethz-b-000690084,
# file calibration_datasets.zip (4,416,030,888 bytes). Its DSpace API
# (/server/api/core/bitstreams/<uuid>) lists an MD5 for it,
# be0b53d38df53cfab699a795f31dbc7b, which the first download matched; the
# SHA-256 of that download is pinned in scripts/euroc.sha256. Steps:
#   1. download with resume (curl -C -) into datasets/euroc/_archives/;
#   2. SHA-256: printed; if scripts/euroc.sha256 has a line for the archive it
#      must match, or the script stops before extracting;
#   3. `unzip -t` checks every member's CRC;
#   4. extract calibration_datasets/<seq>/<seq>.zip (ASL layout) and the
#      target's yaml to datasets/euroc/calibration/<seq>/, leaving out the
#      Mac's __MACOSX/, ._* and .DS_Store, and the rosbag copy;
#   5. validate: cam0 and cam1 each have a data.csv with rows and exactly as
#      many PNGs, and a target yaml is there.
# A sequence that validated before is skipped (marker + re-validation).
#
# Usage: scripts/fetch_euroc_calib.sh [SEQ]   SEQ: cam_checkerboard (default) | cam_april
# Env: EUROC_DIR (default <repo>/datasets/euroc), EUROC_SHA256_FILE,
#      EUROC_URL_CALIBRATION
# Exit: 0 ok, 1 download/verify/layout failure, 2 usage error.
set -euo pipefail

REPO=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
DIR=${EUROC_DIR:-$REPO/datasets/euroc}
SUMS=${EUROC_SHA256_FILE:-$REPO/scripts/euroc.sha256}
URL=${EUROC_URL_CALIBRATION:-https://www.research-collection.ethz.ch/bitstreams/5732e864-10f1-49e7-befb-669ee29ff770/download}
die() { echo "ERROR: $*" >&2; exit 1; }
safe_rm() {  # only ever delete inside $DIR
    [[ -n $DIR && $1 == "$DIR"/* ]] || die "refusing to delete $1 (not under $DIR)"
    rm -rf -- "$1"
}

[[ $# -le 1 ]] || { echo "usage: scripts/fetch_euroc_calib.sh [cam_checkerboard|cam_april]" >&2; exit 2; }
SEQ=${1:-cam_checkerboard}
case $SEQ in
    cam_checkerboard|cam_april) ;;
    *) echo "unknown calibration sequence '$SEQ'; known: cam_checkerboard cam_april" >&2; exit 2 ;;
esac
for c in curl unzip sha256sum; do
    command -v "$c" >/dev/null 2>&1 || die "missing command '$c' (sudo apt-get install curl unzip coreutils)"
done

rows() { grep -vc '^#' "$1" || true; }
validate() {  # seq-dir
    local d=$1 s n_rows n_png
    for s in cam0 cam1; do
        [[ -s $d/mav0/$s/data.csv ]] || die "$SEQ: $s/data.csv missing or empty in $d"
        n_rows=$(rows "$d/mav0/$s/data.csv")
        ((n_rows > 0)) || die "$SEQ: $s/data.csv has no data rows"
        n_png=$(find "$d/mav0/$s/data" -maxdepth 1 -name '*.png' 2>/dev/null | wc -l)
        ((n_rows == n_png)) || die "$SEQ: $s/data.csv lists $n_rows images but $s/data has $n_png PNGs"
    done
    compgen -G "$d/*.yaml" >/dev/null || die "$SEQ: no target yaml in $d"
}

pinned=
[[ -f $SUMS ]] && pinned=$(awk '!/^#/ && $2 == "calibration_datasets.zip" { print $1 }' "$SUMS" | head -n1)

dest=$DIR/calibration/$SEQ
marker=$dest/.fetch_complete
if [[ -f $marker && -d $dest/mav0 ]]; then
    # trust earlier data only if it came from the archive that is pinned now
    marked=$(sed -n 's/^archive_sha256=//p' "$marker")
    if [[ -z $pinned || $marked == "$pinned" ]]; then
        validate "$dest"
        echo "[skip] $SEQ: already extracted and valid ($dest)"
        exit 0
    fi
    echo "  $dest was extracted from an archive with sha256 ${marked:-unknown}, not the pinned $pinned; extracting again" >&2
fi

mkdir -p "$DIR/_archives"
arch=$DIR/_archives/calibration_datasets.zip
if [[ ! -f $arch ]]; then
    echo "  downloading calibration_datasets.zip ($URL)" >&2
    curl -fL -# --retry 3 -C - -o "$arch.part" "$URL" \
        || die "download failed (partial file kept at $arch.part; rerun resumes)"
    mv "$arch.part" "$arch"
fi
sum=$(sha256sum "$arch" | cut -d' ' -f1)
echo "  sha256 $sum  calibration_datasets.zip"
if [[ -n $pinned ]]; then
    [[ $pinned == "$sum" ]] || die "calibration_datasets.zip: sha256 $sum does not match $pinned pinned in $SUMS.
  Delete $arch and download again; if the server really changed the file, update $SUMS in its own commit."
    echo "  sha256 matches $SUMS"
else
    echo "  note: calibration_datasets.zip is not pinned yet; to pin it, add this line to $SUMS:"
    echo "    $sum  calibration_datasets.zip"
fi
unzip -tqq "$arch" >/dev/null 2>&1 || die "calibration_datasets.zip failed its CRC test (truncated or corrupt): $arch"

listing=$(unzip -Z1 "$arch")
member=$(grep -E "(^|/)$SEQ/$SEQ\.zip$" <<< "$listing" | head -n1) || member=
[[ -n $member ]] || die "$SEQ: not found in calibration_datasets.zip (looked for $SEQ/$SEQ.zip)"
prefix=${member%"$SEQ.zip"}
tmp=$DIR/.tmp-calib-$SEQ
[[ -e $tmp ]] && safe_rm "$tmp"
mkdir -p "$tmp/out"
unzip -q "$arch" "$member" -d "$tmp/outer" || die "$SEQ: could not extract $member from the archive"
# the target yaml(s) beside it; exit 11 = no such member, reported by validate below
rc=0
unzip -qo "$arch" "${prefix}*.yaml" -d "$tmp/outer" >/dev/null 2>&1 || rc=$?
((rc == 0 || rc == 11)) || die "$SEQ: unzip failed (exit $rc) extracting the target yaml"
out=$(unzip -q "$tmp/outer/$member" -d "$tmp/out" -x '__MACOSX/*' '*/__MACOSX/*' '._*' '*/._*' '.DS_Store' '*/.DS_Store' 2>&1) \
    || { echo "$out" >&2; die "$SEQ: could not extract $member"; }
cp "$tmp/outer/$prefix"*.yaml "$tmp/out/" 2>/dev/null || true
[[ -d $tmp/out/mav0 ]] || die "$SEQ: no mav0/ inside $member"
validate "$tmp/out"
[[ -e $dest ]] && safe_rm "$dest"
mkdir -p "$(dirname "$dest")"
mv "$tmp/out" "$dest"
safe_rm "$tmp"
printf 'archive_sha256=%s\n' "$sum" > "$marker"
echo "[ok] $SEQ: $(rows "$dest/mav0/cam0/data.csv") stereo frames in $dest"
