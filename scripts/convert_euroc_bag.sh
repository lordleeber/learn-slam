#!/usr/bin/env bash
# convert_euroc_bag.sh — make a ROS 2 (Jazzy) bag of an EuRoC sequence and
# check that topics, types and timestamps survived (ROADMAP step-3, G4).
#
# EuRoC's bags are ROS 1. The room zips that scripts/fetch_euroc.sh downloads
# hold, per sequence, <room>/<SEQ>/<SEQ>.bag next to the ASL zip. Per SEQ:
#   1. the room archive must already be in datasets/euroc/_archives/ and its
#      sha256 must equal the line in scripts/euroc.sha256 (fetch_euroc.sh
#      downloads and pins it); the ASL folder datasets/euroc/<SEQ>/mav0 must
#      exist too (fetch_euroc.sh SEQ), because step 3 checks against it;
#   2. stream <SEQ>.bag out of the zip into a temporary file and convert it
#      with rosbags-convert (the venv's, pinned in requirements-lock.txt) to
#      MCAP, the Jazzy default storage, with the Jazzy message definitions
#      (--dst-typestore ros2_jazzy: std_msgs/Header loses `seq`);
#   3. tools/inspect_euroc_bag.py compares the ROS 2 bag with the ASL files
#      (counts, header.stamp to the ns, pixels of sampled images) and writes
#      datasets/euroc/<SEQ>/ros2_bag_report.json; any mismatch stops here and
#      nothing is kept;
#   4. move the bag to datasets/euroc/<SEQ>/ros2/ and delete the ROS 1 copy.
# Idempotent: skipped when the marker, the bag and the report are there and
# the marker names the same archive sha256.
#
# Usage: scripts/convert_euroc_bag.sh [SEQ ...]   (default: MH_01_easy V1_02_medium)
# Env: EUROC_DIR (default <repo>/datasets/euroc), EUROC_SHA256_FILE,
#      LEARN_SLAM_EVAL_PYTHON (default <repo>/.venv/bin/python)
# Exit: 0 ok, 1 missing input / check failed, 2 usage error.
set -euo pipefail

REPO=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
DIR=${EUROC_DIR:-$REPO/datasets/euroc}
SUMS=${EUROC_SHA256_FILE:-$REPO/scripts/euroc.sha256}
PY=${LEARN_SLAM_EVAL_PYTHON:-$REPO/.venv/bin/python}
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
((${#SEQS[@]})) || SEQS=(MH_01_easy V1_02_medium)
for s in "${SEQS[@]}"; do
    grep -qxF -- "$s" <<< "${KNOWN// /$'\n'}" \
        || { echo "unknown sequence '$s'; known: $(tr '\n' ' ' <<< "$KNOWN")" >&2; exit 2; }
done
for c in unzip sha256sum; do
    command -v "$c" >/dev/null 2>&1 || die "missing command '$c' (sudo apt-get install unzip coreutils)"
done
[[ -x $PY ]] || die "no Python at $PY; run scripts/setup_third_party.sh evo"
CONVERT=$(dirname "$PY")/rosbags-convert
[[ -x $CONVERT ]] || die "no rosbags-convert next to $PY; run scripts/setup_third_party.sh evo"

declare -A CHECKED=()
archive_sha() {  # room -> prints the verified sha256 of its archive
    local room=$1 arch=$DIR/_archives/$1.zip sum pinned
    [[ -f $arch ]] || die "$room.zip not found in $DIR/_archives; run scripts/fetch_euroc.sh first"
    if [[ -z ${CHECKED[$room]:-} ]]; then
        pinned=
        [[ -f $SUMS ]] && pinned=$(awk -v f="$room.zip" '$2 == f { print $1 }' "$SUMS" | head -n1)
        [[ -n $pinned ]] || die "$room.zip has no line in $SUMS (euroc.sha256); fetch_euroc.sh prints the line to pin"
        echo "  checking sha256 of $room.zip" >&2
        sum=$(sha256sum "$arch" | cut -d' ' -f1)
        [[ $sum == "$pinned" ]] || die "$room.zip: sha256 $sum does not match $pinned in $SUMS"
        CHECKED[$room]=$sum
    fi
    echo "${CHECKED[$room]}"
}

convert_seq() {
    local seq=$1 room dest out marker report tmp member sha rv
    room=$(room_of "$seq")
    dest=$DIR/$seq
    out=$dest/ros2
    marker=$out/.convert_complete
    report=$dest/ros2_bag_report.json
    [[ -d $dest/mav0 ]] || die "$seq: ASL folder $dest/mav0 missing; run scripts/fetch_euroc.sh $seq first"
    sha=$(archive_sha "$room")
    if [[ -f $marker && -f $out/metadata.yaml && -s $report ]] \
        && grep -qxF "archive_sha256=$sha" "$marker"; then
        echo "[skip] $seq: ROS 2 bag already converted and checked ($out)"
        return 0
    fi
    member="$room/$seq/$seq.bag"
    unzip -Z1 "$DIR/_archives/$room.zip" "$member" >/dev/null 2>&1 \
        || die "$seq: $member not in $room.zip"
    tmp=$DIR/.tmp-bag-$seq
    [[ -e $tmp ]] && safe_rm "$tmp"
    mkdir -p "$tmp"
    echo "[convert] $seq: $member -> $out"
    unzip -p "$DIR/_archives/$room.zip" "$member" > "$tmp/$seq.bag"
    "$CONVERT" --src "$tmp/$seq.bag" --dst "$tmp/ros2" \
        --dst-storage mcap --dst-typestore ros2_jazzy
    rm -f -- "$tmp/$seq.bag"
    if ! "$PY" "$REPO/tools/inspect_euroc_bag.py" --bag "$tmp/ros2" --mav0 "$dest/mav0" \
            --json "$tmp/report.json"; then
        safe_rm "$tmp"
        die "$seq: the converted bag does not match the ASL data (see FAIL lines above); nothing kept"
    fi
    rv=$("$PY" -c 'from importlib.metadata import version; print(version("rosbags"))')
    "$PY" - "$tmp/report.json" "$room" "$member" "$sha" "$rv" <<'PY'
import json, sys
p, room, member, sha, rv = sys.argv[1:]
d = json.load(open(p))
d["source"] = {"archive": f"{room}.zip", "member": member, "archive_sha256": sha,
               "converter": f"rosbags-convert {rv} --dst-storage mcap --dst-typestore ros2_jazzy"}
json.dump(d, open(p, "w"), indent=2)
PY
    [[ -e $out ]] && safe_rm "$out"
    mv "$tmp/ros2" "$out"
    mv "$tmp/report.json" "$report"
    safe_rm "$tmp"
    printf 'archive_sha256=%s\nrosbags=%s\n' "$sha" "$rv" > "$marker"
    echo "[ok] $seq: $out (report $report)"
}

for s in "${SEQS[@]}"; do convert_seq "$s"; done
echo "done: ${SEQS[*]}"
