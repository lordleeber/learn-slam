#!/usr/bin/env bash
# fetch_euroc.sh — download EuRoC MAV sequences in ASL format and check them.
#
# Source (2026-12): the ETH Research Collection, DOI 10.3929/ethz-b-000690084,
# which serves ONE ZIP PER ROOM (Machine Hall ~12.1 GB, Vicon Room 1 ~5.8 GB,
# Vicon Room 2 ~5.7 GB) and publishes no checksums. So, per room archive:
#   1. download with resume (curl -C -) into datasets/euroc/_archives/;
#   2. SHA-256: always printed; if scripts/euroc.sha256 has a line for the
#      archive, it must match or the script stops before extracting.
#      The first download on a trusted network is the reference: commit the
#      printed line to scripts/euroc.sha256 so every later download is checked;
#   3. `unzip -t` checks every member's CRC (catches truncated downloads);
# then per sequence:
#   4. find it in the archive, either as the historical per-sequence ASL zip
#      (<room>/<SEQ>/<SEQ>.zip) or as plain directories (<room>/<SEQ>/mav0/);
#   5. extract to datasets/euroc/<SEQ>/mav0 and validate: cam0, cam1, imu0 and
#      state_groundtruth_estimate0 each have a data.csv with rows, and every
#      camera has exactly as many PNGs as rows in its data.csv.
# A sequence that validated before is skipped (marker + re-validation).
#
# Usage: scripts/fetch_euroc.sh [SEQ ...]
#        default: MH_01_easy V1_01_easy V1_02_medium (ROADMAP step-1)
# Env: EUROC_DIR (default <repo>/datasets/euroc), EUROC_SHA256_FILE,
#      EUROC_URL_MACHINE_HALL, EUROC_URL_VICON_ROOM1, EUROC_URL_VICON_ROOM2
# Exit: 0 ok, 1 download/verify/layout failure, 2 usage error.
set -euo pipefail

REPO=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
DIR=${EUROC_DIR:-$REPO/datasets/euroc}
SUMS=${EUROC_SHA256_FILE:-$REPO/scripts/euroc.sha256}
RC=https://www.research-collection.ethz.ch/bitstreams
declare -A URL=(
    [machine_hall]=${EUROC_URL_MACHINE_HALL:-$RC/7b2419c1-62b5-4714-b7f8-485e5fe3e5fe/download}
    [vicon_room1]=${EUROC_URL_VICON_ROOM1:-$RC/02ecda9a-298f-498b-970c-b7c44334d880/download}
    [vicon_room2]=${EUROC_URL_VICON_ROOM2:-$RC/ea12bc01-3677-4b4c-853d-87c7870b8c44/download}
)
KNOWN="MH_01_easy MH_02_easy MH_03_medium MH_04_difficult MH_05_difficult
V1_01_easy V1_02_medium V1_03_difficult V2_01_easy V2_02_medium V2_03_difficult"

die() { echo "ERROR: $*" >&2; exit 1; }

safe_rm() {  # only ever delete inside $DIR
    [[ -n $DIR && $1 == "$DIR"/* ]] || die "refusing to delete $1 (not under $DIR)"
    rm -rf -- "$1"
}

room_of() {
    case $1 in
        MH_*) echo machine_hall ;;
        V1_*) echo vicon_room1 ;;
        V2_*) echo vicon_room2 ;;
    esac
}

SEQS=("$@")
((${#SEQS[@]})) || SEQS=(MH_01_easy V1_01_easy V1_02_medium)
for s in "${SEQS[@]}"; do
    grep -qxF -- "$s" <<< "${KNOWN// /$'\n'}" \
        || { echo "unknown sequence '$s'; known: $(tr '\n' ' ' <<< "$KNOWN")" >&2; exit 2; }
done
for c in curl unzip sha256sum; do
    command -v "$c" >/dev/null 2>&1 || die "missing command '$c' (sudo apt-get install curl unzip coreutils)"
done

mkdir -p "$DIR/_archives"

# ---- validation of one extracted mav0 directory ----------------------------
rows() { grep -vc '^#' "$1" || true; }  # data rows (grep -c exits 1 on zero matches)

validate_mav0() {  # mav0-dir seq ; dies with the first problem found
    local m=$1 seq=$2 s n_rows n_png
    for s in cam0 cam1 imu0 state_groundtruth_estimate0; do
        [[ -s $m/$s/data.csv ]] || die "$seq: $s/data.csv missing or empty in $m"
        n_rows=$(rows "$m/$s/data.csv")
        ((n_rows > 0)) || die "$seq: $s/data.csv has no data rows"
    done
    for s in cam0 cam1; do
        n_rows=$(rows "$m/$s/data.csv")
        n_png=$(find "$m/$s/data" -maxdepth 1 -name '*.png' 2>/dev/null | wc -l)
        ((n_rows == n_png)) || die "$seq: $s/data.csv lists $n_rows images but $s/data has $n_png PNGs"
    done
}

# ---- per room archive: download, checksum, CRC test (once per run) ---------
declare -A READY=()
prepare_archive() {  # room -> path of a verified archive
    local room=$1 arch=$DIR/_archives/$1.zip
    [[ -n ${READY[$room]:-} ]] && return 0
    if [[ ! -f $arch ]]; then
        echo "  downloading $room (${URL[$room]})" >&2
        curl -fL -# --retry 3 -C - -o "$arch.part" "${URL[$room]}" \
            || die "$room: download failed (partial file kept at $arch.part; rerun resumes)"
        mv "$arch.part" "$arch"
    fi
    local sum pinned
    sum=$(sha256sum "$arch" | cut -d' ' -f1)
    echo "  sha256 $sum  $room.zip"
    pinned=
    if [[ -f $SUMS ]]; then
        pinned=$(awk -v f="$room.zip" '$2 == f { print $1 }' "$SUMS" | head -n1)
    fi
    if [[ -n $pinned ]]; then
        [[ $pinned == "$sum" ]] || die "$room.zip: sha256 $sum does not match $pinned pinned in $SUMS.
  Delete $arch and download again; if the server really changed the file, update $SUMS in its own commit."
        echo "  sha256 matches $SUMS"
    else
        echo "  note: $room.zip is not pinned yet; to pin it, add this line to $SUMS:"
        echo "    $sum  $room.zip"
    fi
    unzip -tqq "$arch" >/dev/null 2>&1 || die "$room.zip: archive failed its CRC test (truncated or corrupt): $arch"
    READY[$room]=1
}

# ---- per sequence ------------------------------------------------------------
fetch_seq() {
    local seq=$1 room dest marker tmp arch listing member m
    room=$(room_of "$seq")
    dest=$DIR/$seq
    marker=$dest/.fetch_complete
    if [[ -f $marker && -d $dest/mav0 ]]; then
        validate_mav0 "$dest/mav0" "$seq"
        echo "[skip] $seq: already extracted and valid ($dest)"
        return 0
    fi
    prepare_archive "$room"
    arch=$DIR/_archives/$room.zip
    listing=$(unzip -Z1 "$arch")
    tmp=$DIR/.tmp-$seq
    [[ -e $tmp ]] && safe_rm "$tmp"
    mkdir -p "$tmp"
    member=$(grep -E "(^|/)$seq/$seq\.zip$" <<< "$listing" | head -n1) || member=
    # The archives were made on a Mac: they also hold __MACOSX/ trees,
    # AppleDouble "._*" files and .DS_Store. None of it is data; the
    # __MACOSX/mav0 inside V1_01_easy.zip would otherwise look like a second
    # mav0. Leave all of it out of every extraction.
    local -a junk=(-x '__MACOSX/*' '*/__MACOSX/*' '._*' '*/._*' '.DS_Store' '*/.DS_Store')
    # unzip warns "caution: excluded filename not matched" for every pattern
    # that an archive happens not to contain; that is expected, so drop just
    # those lines and keep any other message. A real failure still exits 1.
    unzip_x() {
        local out rc=0
        out=$(unzip -q "$@" 2>&1) || rc=$?
        if [[ -n $out ]]; then
            grep -v '^caution: excluded filename not matched' <<< "$out" >&2 || true
        fi
        return "$rc"
    }
    if [[ -n $member ]]; then
        unzip -q "$arch" "$member" -d "$tmp/outer"
        unzip_x "$tmp/outer/$member" -d "$tmp/inner" "${junk[@]}"
        m=$(find "$tmp/inner" -maxdepth 3 -type d -name mav0)
    else
        member=$(grep -E "(^|/)$seq/mav0/" <<< "$listing" | head -n1) || member=
        [[ -n $member ]] || die "$seq: not found in $room.zip (looked for $seq/$seq.zip and $seq/mav0/).
  First entries of the archive:
$(head -n 15 <<< "$listing")"
        local prefix=${member%%mav0/*}
        unzip_x "$arch" "${prefix}mav0/*" -d "$tmp/inner" "${junk[@]}"
        m=$tmp/inner/${prefix}mav0
    fi
    [[ -n $m && $(wc -l <<< "$m") -eq 1 && -d $m ]] || die "$seq: expected exactly one mav0 directory after extraction, found: ${m:-none}"
    validate_mav0 "$m" "$seq"
    [[ -e $dest ]] && safe_rm "$dest"
    mkdir -p "$dest"
    mv "$m" "$dest/mav0"
    safe_rm "$tmp"
    printf 'room=%s\narchive_sha256=%s\n' "$room" "$(sha256sum "$arch" | cut -d' ' -f1)" > "$marker"
    echo "[ok] $seq: $(rows "$dest/mav0/cam0/data.csv") stereo frames, $(rows "$dest/mav0/imu0/data.csv") IMU rows, $(rows "$dest/mav0/state_groundtruth_estimate0/data.csv") ground-truth rows"
}

for s in "${SEQS[@]}"; do fetch_seq "$s"; done
echo "done: ${SEQS[*]} in $DIR"
