#!/usr/bin/env bash
# setup_third_party.sh — rebuild every third-party dependency from pinned
# sources, so a new machine can reproduce this repo's environment.
#
# What it reads:
#   scripts/third_party.lock   one component per line (see that file)
#   scripts/<requirements>     pinned Python packages for kind=pip
#   patches/<name>/*.patch     local changes to a component, applied in
#                              file-name order (every change goes here,
#                              even a one-line one, or a rebuild loses it)
# What it writes (all git-ignored):
#   third_party/src/<name>     source checked out at the pinned commit
#                              (kind=orbslam3 also builds INTO it, see below)
#   third_party/build/<name>   CMake build tree
#   third_party/install/       shared install prefix (CMAKE_PREFIX_PATH)
#   third_party/stamps/<name>  what was built: commit, args, patch hashes
#   third_party/downloads/     archives for kind=archive (kept, checked by sha256)
#   third_party/opt/<name>     a kind=archive component, unpacked
#   .venv/                     Python venv for kind=pip
#
# Idempotent: a component is skipped ONLY when its stamp matches what the
# lock and patches ask for now AND every file it installed still exists.
# subdir=<path> (kind=cmake): configure from that directory of the checkout.
# deps=<a,b> in the lock: the component is built against those (earlier)
# components, so their stamps are part of its stamp: rebuilding a
# dependency rebuilds everything that depends on it.
# Fail loud: any other surprise stops the script with exit 1 (missing
# system package, source at another commit, a patch that neither applies
# nor is already applied, a hand-edited source tree). Usage errors exit 2.
#
# Usage: scripts/setup_third_party.sh [name ...]   (default: all in lock)
# Env (mainly for tests): LEARN_SLAM_LOCK, LEARN_SLAM_THIRD_PARTY,
#   LEARN_SLAM_PATCHES, LEARN_SLAM_VENV, LEARN_SLAM_PYTHON (default python3),
#   JOBS (default nproc)
set -euo pipefail

REPO=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
LOCK=${LEARN_SLAM_LOCK:-$REPO/scripts/third_party.lock}
TP=${LEARN_SLAM_THIRD_PARTY:-$REPO/third_party}
PATCHES=${LEARN_SLAM_PATCHES:-$REPO/patches}
VENV=${LEARN_SLAM_VENV:-$REPO/.venv}
PYTHON=${LEARN_SLAM_PYTHON:-python3}
JOBS=${JOBS:-$(nproc)}
PREFIX=$TP/install

die() { echo "ERROR: $*" >&2; exit 1; }
usage() { echo "usage: $0 [component ...]" >&2; exit 2; }

# Delete only paths inside $TP: a typo or an empty variable must never turn
# into rm -rf of something else.
safe_rm() {
    local p=$1
    [[ -n $TP && $p == "$TP"/* ]] || die "refusing to delete $p (not under $TP)"
    rm -rf -- "$p"
}

sha256_of() { sha256sum | cut -d' ' -f1; }

# ---- read the lock -------------------------------------------------------
[[ -f $LOCK ]] || die "lock file not found: $LOCK"
LOCK_DIR=$(cd "$(dirname "$LOCK")" && pwd)
declare -A F=()
NAMES=()
while read -r name rest || [[ -n ${name:-} ]]; do  # keep a last line with no newline
    [[ -z $name || $name == \#* ]] && continue
    NAMES+=("$name")
    for kv in $rest; do
        [[ $kv == *=* ]] || die "$LOCK: '$kv' in line '$name' is not key=value"
        F["$name.${kv%%=*}"]=${kv#*=}
    done
    case ${F[$name.kind]:-} in
        cmake|orbslam3|source) for k in url commit; do
                   [[ -n ${F[$name.$k]:-} ]] || die "$LOCK: $name needs $k="; done
               [[ ${F[$name.commit]} =~ ^[0-9a-f]{40}$ ]] \
                   || die "$LOCK: $name commit must be a full 40-hex hash" ;;
        pip)   [[ -n ${F[$name.requirements]:-} ]] || die "$LOCK: $name needs requirements=" ;;
        archive) for k in url sha256 check; do
                   [[ -n ${F[$name.$k]:-} ]] || die "$LOCK: $name needs $k="; done
               [[ ${F[$name.sha256]} =~ ^[0-9a-f]{64}$ ]] \
                   || die "$LOCK: $name sha256 must be 64 lower-case hex digits" ;;
        *)     die "$LOCK: $name has unknown kind '${F[$name.kind]:-}'" ;;
    esac
    if [[ -n ${F[$name.submodules]+set} ]]; then
        [[ ${F[$name.kind]} == source && ${F[$name.submodules]} == recursive ]] \
            || die "$LOCK: $name: submodules= is only for kind=source and must be 'recursive'"
    fi
    # venv= (kind=pip) and prefix= (kind=cmake) name a directory under
    # third_party/opt/: a plain name, so a typo can never point elsewhere
    for k in venv prefix; do
        [[ -n ${F[$name.$k]+set} ]] || continue
        v=${F[$name.$k]}
        [[ $v =~ ^[A-Za-z0-9][A-Za-z0-9._-]*$ && $v != *..* ]] \
            || die "$LOCK: $name: $k='$v' must be a plain directory name (third_party/opt/<name>)"
        case $k:${F[$name.kind]} in venv:pip|prefix:cmake) ;;
            *) die "$LOCK: $name: $k= does not apply to kind=${F[$name.kind]}" ;; esac
    done
    # subdir= (kind=cmake): configure from this directory of the checkout
    # (step-15: OpenVINS builds from ov_msckf/); a relative path inside it
    if [[ -n ${F[$name.subdir]+set} ]]; then
        v=${F[$name.subdir]}
        [[ ${F[$name.kind]} == cmake ]] || die "$LOCK: $name: subdir= is only for kind=cmake"
        [[ -n $v && $v != /* && /$v/ != */../* ]] \
            || die "$LOCK: $name: subdir='$v' must be a relative path inside the checkout"
    fi
    IFS=, read -r -a ds <<< "${F[$name.deps]:-}"
    for d in "${ds[@]}"; do
        [[ -z $d ]] && continue
        known=no
        for n in "${NAMES[@]}"; do [[ $n == "$d" && $n != "$name" ]] && known=yes; done
        [[ $known == yes ]] || die "$LOCK: $name has deps=$d, which is not an earlier line of the lock"
    done
done < "$LOCK"

SELECTED=("${NAMES[@]}")
if (($#)); then
    SELECTED=()
    for want in "$@"; do
        [[ $want == -* ]] && usage
        found=no
        for n in "${NAMES[@]}"; do [[ $n == "$want" ]] && found=yes; done
        [[ $found == yes ]] || { echo "unknown component '$want' (lock has: ${NAMES[*]})" >&2; exit 2; }
    done
    # build in lock order, whatever order the names were given in, so a
    # dependency is always built before what depends on it
    for n in "${NAMES[@]}"; do
        for want in "$@"; do [[ $want == "$n" ]] && { SELECTED+=("$n"); break; }; done
    done
fi

# ---- system dependencies: check, never install silently -------------------
need_cmd() { command -v "$1" >/dev/null 2>&1 || die "missing command '$1' ($2)"; }
missing_apt=()
for n in "${SELECTED[@]}"; do
    IFS=, read -r -a pkgs <<< "${F[$n.apt]:-}"
    if [[ -n ${F[$n.apt_file]:-} ]]; then  # one package per line, # comments
        af=$LOCK_DIR/${F[$n.apt_file]}
        [[ -f $af ]] || die "$n: apt_file not found: $af"
        mapfile -t more < <(sed -e 's/#.*//' -e 's/[[:space:]]//g' -e '/^$/d' "$af")
        pkgs+=("${more[@]}")
    fi
    for p in "${pkgs[@]}"; do
        [[ -z $p ]] && continue
        status=$(dpkg-query -W -f='${Status}' "$p" 2>/dev/null) || status=
        if [[ $status != "install ok installed" ]]; then missing_apt+=("$p"); fi
    done
    case ${F[$n.kind]} in
        source) need_cmd git "apt-get install git" ;;
        cmake|orbslam3) need_cmd git "apt-get install git"; need_cmd cmake "apt-get install cmake"
               need_cmd c++ "apt-get install build-essential"
               need_cmd tar "apt-get install tar" ;;
        archive) need_cmd curl "apt-get install curl"; need_cmd tar "apt-get install tar"
               need_cmd bzip2 "apt-get install bzip2" ;;
        pip)   need_cmd "$PYTHON" "apt-get install python3"
               "$PYTHON" -c 'import sys; sys.exit(0 if sys.version_info >= (3, 11) else 1)' \
                   || die "$PYTHON is $("$PYTHON" -V 2>&1); evo needs Python >= 3.11" ;;
    esac
done
if ((${#missing_apt[@]})); then
    mapfile -t missing_apt < <(printf '%s\n' "${missing_apt[@]}" | sort -u)
    die "missing system packages: ${missing_apt[*]}
  install them with:  sudo apt-get install ${missing_apt[*]}"
fi

mkdir -p "$TP/src" "$TP/build" "$TP/stamps" "$PREFIX"

# ---- kind=cmake ----------------------------------------------------------
fetch_source() {  # name url commit src
    local name=$1 url=$2 commit=$3 src=$4
    if [[ ! -d $src/.git ]]; then
        echo "  fetching $url @ ${commit:0:12}"
        local tmp=$src.partial
        [[ -e $tmp ]] && safe_rm "$tmp"
        git init -q "$tmp"
        git -C "$tmp" remote add origin "$url"
        git -C "$tmp" fetch -q --depth 1 origin "$commit"
        git -C "$tmp" -c advice.detachedHead=false checkout -q FETCH_HEAD
        mv "$tmp" "$src"
    fi
    local head
    head=$(git -C "$src" rev-parse HEAD)
    [[ $head == "$commit" ]] || die "$name: $src is at $head but the lock pins $commit.
  The lock changed or the tree was moved by hand. Keep any local change as a
  patch in patches/$name/, then delete $src and run again."
}

apply_patches() {  # name src  -> sets USED_PATCHES to the patch files handled
    # Runs in the main shell (not in $(...) or <(...)) so that die() really
    # stops the script: an exit inside a process substitution would only end
    # that subshell and the build would go on without the patch.
    local name=$1 src=$2 p err
    USED_PATCHES=()
    shopt -s nullglob
    local list=("$PATCHES/$name"/*.patch)
    shopt -u nullglob
    for p in "${list[@]}"; do
        if git -C "$src" apply --reverse --check "$p" 2>/dev/null; then
            echo "  [patch] $(basename "$p"): already applied"
        elif err=$(git -C "$src" apply --check "$p" 2>&1); then
            git -C "$src" apply "$p"
            echo "  [patch] $(basename "$p"): applied"
        else
            die "$name: patch $(basename "$p") neither applies nor is already applied
  ($p)
$err"
        fi
        USED_PATCHES+=("$p")
    done
}

check_tree_matches_patches() {  # name src patchfile...
    local name=$1 src=$2; shift 2
    local allowed=() f p numstat status
    for p in "$@"; do
        numstat=$(git -C "$src" apply --numstat -R "$p")
        while read -r _ _ f; do allowed+=("$f"); done <<< "$numstat"
    done
    status=$(git -C "$src" status --porcelain --untracked-files=all)
    [[ -z $status ]] && return 0
    # IFS= keeps the leading space of " M path"; the path starts at column 4.
    while IFS= read -r f; do
        f=${f:3}
        local ok=no
        for p in "${allowed[@]}"; do [[ $p == "$f" ]] && ok=yes; done
        [[ $ok == yes ]] || die "$name: $src/$f is modified but no patch in patches/$name/ touches it.
  Save the change as a patch (git -C $src diff > patches/$name/NNNN-why.patch)
  or discard it (git -C $src checkout -- $f), then run again."
    done <<< "$status"
}

uninstall_previous() {  # build dir [prefix]: remove what the last install of it put there
    # cmake --install skips a file whose destination looks up to date by
    # timestamp, so a rebuilt-but-same-size header could silently stay old.
    # Removing the previous install first makes every rebuild install fresh.
    local m=$1/install_manifest.txt f pfx=${2:-$PREFIX}
    [[ -f $m ]] || return 0
    while IFS= read -r f || [[ -n $f ]]; do
        [[ -z $f ]] && continue
        [[ $f == "$pfx"/* ]] || die "install manifest $m lists $f outside $pfx"
        rm -f -- "$f"
    done < "$m"
    rm -f -- "$m"
}

install_complete() {  # build dir -> 0 if every installed file still exists
    local m=$1/install_manifest.txt f
    [[ -s $m ]] || return 1
    # CMake writes the manifest without a final newline; "|| [[ -n $f ]]"
    # keeps the last entry, which plain "read" would drop.
    while IFS= read -r f || [[ -n $f ]]; do [[ -e $f ]] || return 1; done < "$m"
}

deps_stamp() {  # name -> one line per dependency: its name and stamp hash
    local name=$1 d ds
    IFS=, read -r -a ds <<< "${F[$name.deps]:-}"
    for d in "${ds[@]}"; do
        [[ -z $d ]] && continue
        [[ -s $TP/stamps/$d ]] || die "$name depends on $d, which is not built yet.
  Build it first: $0 $d $name"
        echo "dep=$d $(sha256_of < "$TP/stamps/$d")"
    done
}

do_cmake() {
    local name=$1 url=${F[$1.url]} commit=${F[$1.commit]}
    local src=$TP/src/$name build=$TP/build/$name stamp=$TP/stamps/$name
    # prefix=<dir>: install into third_party/opt/<dir> instead of the shared
    # prefix (step-4: the XRCE agent's superbuild brings its own Fast DDS,
    # which must not shadow ROS 2's)
    local pfx=$PREFIX
    if [[ -n ${F[$name.prefix]:-} ]]; then pfx=$TP/opt/${F[$name.prefix]}; fi
    local -a args=()
    IFS=, read -r -a args <<< "${F[$name.cmake]:-}"
    fetch_source "$name" "$url" "$commit" "$src"
    apply_patches "$name" "$src"
    local -a used=("${USED_PATCHES[@]}")
    check_tree_matches_patches "$name" "$src" "${used[@]}"

    local want p
    want=$(
        echo "name=$name"
        echo "commit=$commit"
        echo "cmake=${F[$name.cmake]:-}"
        if [[ -n ${F[$name.subdir]:-} ]]; then echo "subdir=${F[$name.subdir]}"; fi
        if [[ $pfx != "$PREFIX" ]]; then echo "prefix=$pfx"; fi
        for p in "${used[@]}"; do echo "patch=$(basename "$p") $(sha256_of < "$p")"; done
        echo "tree=$(git -C "$src" diff HEAD --binary | sha256_of)"
        deps_stamp "$name"
    )
    if [[ -f $stamp ]] && [[ $(cat "$stamp") == "$want" ]] && install_complete "$build"; then
        echo "[skip] $name: built at ${commit:0:12}, stamp matches, install complete"
        return 0
    fi
    local cmsrc=$src
    if [[ -n ${F[$name.subdir]:-} ]]; then
        cmsrc=$src/${F[$name.subdir]}
        [[ -f $cmsrc/CMakeLists.txt ]] || die "$name: subdir=${F[$name.subdir]} has no CMakeLists.txt in $src"
    fi
    echo "[build] $name @ ${commit:0:12}"
    rm -f -- "$stamp"
    cmake -S "$cmsrc" -B "$build" -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_INSTALL_PREFIX="$pfx" -DCMAKE_PREFIX_PATH="$PREFIX" "${args[@]}"
    cmake --build "$build" -j "$JOBS"
    uninstall_previous "$build" "$pfx"
    cmake --install "$build"
    printf '%s\n' "$want" > "$stamp.tmp"
    mv "$stamp.tmp" "$stamp"
}

# ---- kind=orbslam3 ---------------------------------------------------------
# ORB-SLAM3 v1.0 has no install step. This replays its build.sh: build
# Thirdparty/DBoW2 and Thirdparty/g2o (each writes its .so to <dir>/lib),
# unpack Vocabulary/ORBvoc.txt.tar.gz, then build the main project, which
# writes lib/libORB_SLAM3.so and the example binaries INTO THE SOURCE TREE
# (upstream sets CMAKE_LIBRARY_OUTPUT_DIRECTORY and RUNTIME_OUTPUT_DIRECTORY
# to ${PROJECT_SOURCE_DIR}/...). Upstream's .gitignore ignores all of those,
# so the hand-edit check still sees a clean tree. Only the build trees go to
# third_party/build/<name>/{DBoW2,g2o,main}. Thirdparty/Sophus is header-only
# and needs no build (build.sh builds only its tests).
# "Complete" = every file in ORB_OUTPUTS exists; they are deleted before a
# rebuild so a failed build can never leave old binaries that look done.
ORB_OUTPUTS=(
    lib/libORB_SLAM3.so
    Thirdparty/DBoW2/lib/libDBoW2.so
    Thirdparty/g2o/lib/libg2o.so
    Vocabulary/ORBvoc.txt
    Examples/Monocular/mono_euroc
    Examples/Stereo/stereo_euroc
    Examples/Monocular-Inertial/mono_inertial_euroc
    Examples/Stereo-Inertial/stereo_inertial_euroc
)

do_orbslam3() {
    local name=$1 url=${F[$1.url]} commit=${F[$1.commit]}
    local src=$TP/src/$name build=$TP/build/$name stamp=$TP/stamps/$name
    local -a args=()
    IFS=, read -r -a args <<< "${F[$name.cmake]:-}"
    fetch_source "$name" "$url" "$commit" "$src"
    apply_patches "$name" "$src"
    local -a used=("${USED_PATCHES[@]}")
    check_tree_matches_patches "$name" "$src" "${used[@]}"

    local want p o complete=yes
    want=$(
        echo "name=$name"
        echo "kind=orbslam3"
        echo "commit=$commit"
        echo "cmake=${F[$name.cmake]:-}"
        for p in "${used[@]}"; do echo "patch=$(basename "$p") $(sha256_of < "$p")"; done
        echo "tree=$(git -C "$src" diff HEAD --binary | sha256_of)"
        deps_stamp "$name"
    )
    for o in "${ORB_OUTPUTS[@]}"; do [[ -e $src/$o ]] || complete=no; done
    if [[ -f $stamp ]] && [[ $(cat "$stamp") == "$want" ]] && [[ $complete == yes ]]; then
        echo "[skip] $name: built at ${commit:0:12}, stamp matches, all outputs present"
        return 0
    fi
    echo "[build] $name @ ${commit:0:12}"
    rm -f -- "$stamp"
    for o in "${ORB_OUTPUTS[@]}"; do rm -f -- "${src:?}/$o"; done
    local sub
    for sub in DBoW2 g2o; do
        cmake -S "$src/Thirdparty/$sub" -B "$build/$sub" -DCMAKE_BUILD_TYPE=Release
        cmake --build "$build/$sub" -j "$JOBS"
    done
    # unpack to a temporary file in the BUILD tree first, then move it in:
    # an interrupted tar must leave neither a half-written ORBvoc.txt that
    # counts as an output, nor a stray file in the source tree (upstream's
    # .gitignore would not ignore it, and the hand-edit check would stop
    # every later run)
    mkdir -p "$build"
    tar -xzf "$src/Vocabulary/ORBvoc.txt.tar.gz" -O ORBvoc.txt > "$build/ORBvoc.txt.partial"
    mv "$build/ORBvoc.txt.partial" "$src/Vocabulary/ORBvoc.txt"
    cmake -S "$src" -B "$build/main" -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_PREFIX_PATH="$PREFIX" "${args[@]}"
    cmake --build "$build/main" -j "$JOBS"
    for o in "${ORB_OUTPUTS[@]}"; do
        [[ -e $src/$o ]] || die "$name: build finished but $o is missing"
    done
    printf '%s\n' "$want" > "$stamp.tmp"
    mv "$stamp.tmp" "$stamp"
}

# ---- kind=pip ------------------------------------------------------------
do_pip() {
    local name=$1 req=$LOCK_DIR/${F[$1.requirements]} stamp=$TP/stamps/$1
    # venv=<dir>: a venv of its own in third_party/opt/<dir> (step-4: PX4's
    # build tools pin other numpy/jinja2 versions than evo); default $VENV
    local VENV=$VENV
    if [[ -n ${F[$name.venv]:-} ]]; then VENV=$TP/opt/${F[$name.venv]}; fi
    [[ -f $req ]] || die "$name: requirements file not found: $req"
    local want
    want=$(echo "name=$name"; echo "python=$("$PYTHON" -V 2>&1)"; echo "req=$(sha256_of < "$req")"
           if [[ -n ${F[$name.venv]:-} ]]; then echo "venv=$VENV"; fi)
    if [[ -f $stamp ]] && [[ $(cat "$stamp") == "$want" ]] && [[ -x $VENV/bin/python ]] \
        && "$VENV/bin/python" - "$req" <<'PY'
import sys
from importlib.metadata import version, PackageNotFoundError
bad = []
for line in open(sys.argv[1]):
    line = line.split("#")[0].strip()
    if not line:
        continue
    pkg, want = line.split("==")
    try:
        have = version(pkg)
    except PackageNotFoundError:
        have = None
    if have != want:
        bad.append(f"{pkg}: want {want}, have {have}")
if bad:
    print("  venv differs from lock: " + "; ".join(bad))
    sys.exit(1)
PY
    then
        echo "[skip] $name: venv $VENV matches $(basename "$req")"
        return 0
    fi
    echo "[build] $name: venv $VENV from $(basename "$req")"
    rm -f -- "$stamp"
    # A venv is tied to the interpreter that made it: if LEARN_SLAM_PYTHON
    # changed, installing into the old venv would leave the old Python in
    # place while the stamp claims the new one. Recreate it instead; delete
    # only a directory that really is a venv (has pyvenv.cfg).
    if [[ -x $VENV/bin/python ]]; then
        local have wantv
        have=$("$VENV/bin/python" -c 'import sys; print("%d.%d.%d" % sys.version_info[:3])')
        wantv=$("$PYTHON" -c 'import sys; print("%d.%d.%d" % sys.version_info[:3])')
        if [[ $have != "$wantv" ]]; then
            [[ -f $VENV/pyvenv.cfg ]] || die "$VENV exists but is not a venv (no pyvenv.cfg); refusing to delete it"
            echo "  venv is Python $have, $PYTHON is $wantv: recreating $VENV"
            rm -rf -- "$VENV"
        fi
    fi
    [[ -x $VENV/bin/python ]] || { mkdir -p "$(dirname "$VENV")"; "$PYTHON" -m venv "$VENV"; }
    "$VENV/bin/python" -m pip install --disable-pip-version-check -q -r "$req"
    printf '%s\n' "$want" > "$stamp.tmp"
    mv "$stamp.tmp" "$stamp"
}

# ---- kind=source ---------------------------------------------------------
# Fetch only (step-4: PX4-Autopilot, px4_msgs): third_party/src/<name> at
# the pinned commit, local patches applied, nothing built or installed here
# (PX4 builds in its own tree with `make px4_sitl`, px4_msgs in the ROS 2
# build). submodules=recursive: every submodule, nested ones too, checked
# out at the commit its superproject records, so the one pinned commit pins
# them all. "Complete" = stamp matches and no submodule is uninitialised.
# A submodule at another commit than recorded is a hand edit: fail loud.
check_submodules_pinned() {  # name src
    local name=$1 src=$2 bad
    # git sets $displaypath and $sha1 (the recorded commit) per submodule
    bad=$(git -C "$src" submodule foreach --quiet --recursive \
        'h=$(git rev-parse HEAD); if [ "$h" != "$sha1" ]; then echo "  $displaypath is at $h, the superproject records $sha1"; fi')
    [[ -z $bad ]] || die "$name: submodules moved away from the commits $src records:
$bad
  Keep any local change as a patch, then: git -C $src submodule update --init --recursive"
}

submodules_missing() {  # src -> 0 if any submodule is not initialised
    # read all of it first: `| grep -q` under pipefail fails with SIGPIPE
    # (141) when grep stops early and git still writes (self-review)
    local st
    st=$(git -C "$1" submodule status --recursive)
    grep -q '^-' <<< "$st"
}

do_source() {
    local name=$1 url=${F[$1.url]} commit=${F[$1.commit]} sub=${F[$1.submodules]:-}
    local src=$TP/src/$name stamp=$TP/stamps/$name missing=no
    fetch_source "$name" "$url" "$commit" "$src"
    if [[ $sub == recursive ]]; then
        check_submodules_pinned "$name" "$src"
        if submodules_missing "$src"; then missing=yes; fi
    fi
    apply_patches "$name" "$src"
    local -a used=("${USED_PATCHES[@]}")
    check_tree_matches_patches "$name" "$src" "${used[@]}"
    local want p
    want=$(
        echo "name=$name"
        echo "kind=source"
        echo "commit=$commit"
        echo "submodules=$sub"
        for p in "${used[@]}"; do echo "patch=$(basename "$p") $(sha256_of < "$p")"; done
        echo "tree=$(git -C "$src" diff HEAD --binary | sha256_of)"
    )
    if [[ $missing == no ]] && [[ -f $stamp ]] && [[ $(cat "$stamp") == "$want" ]]; then
        echo "[skip] $name: source at ${commit:0:12}${sub:+ with submodules}, stamp matches"
        return 0
    fi
    echo "[build] $name: source @ ${commit:0:12}${sub:+ with submodules}"
    rm -f -- "$stamp"
    if [[ $sub == recursive ]]; then
        # --depth 1 fetches just the recorded commits; a server that refuses
        # a shallow fetch by hash gets a second, full try
        git -C "$src" submodule update -q --init --recursive --depth 1 --jobs "$JOBS" \
            || git -C "$src" submodule update -q --init --recursive --jobs "$JOBS"
        check_submodules_pinned "$name" "$src"
        if submodules_missing "$src"; then
            die "$name: some submodules are still not initialised in $src"
        fi
    fi
    printf '%s\n' "$want" > "$stamp.tmp"
    mv "$stamp.tmp" "$stamp"
}

# ---- kind=archive ------------------------------------------------------------
# A prebuilt binary archive (step-3: ROS 2 Jazzy from github.com/ros2/ros2
# releases, because packages.ros.org is not reachable everywhere). Pinned by
# url + sha256; unpacked into $TP/opt/<name> WITHOUT the archive's single
# top-level directory. "Complete" = stamp (url, sha256) matches and the
# check= file exists inside. The download is kept in $TP/downloads and
# reused only when its sha256 matches; a mismatch is fatal (never silently
# re-downloaded: a server that changed the file must be noticed).
do_archive() {
    local name=$1 url=${F[$1.url]} sha=${F[$1.sha256]} check=${F[$1.check]}
    local dl=$TP/downloads dest=$TP/opt/$name stamp=$TP/stamps/$name
    local file=$dl/${url##*/} want have
    want=$(echo "name=$name"; echo "kind=archive"; echo "url=$url"; echo "sha256=$sha")
    if [[ -f $stamp ]] && [[ $(cat "$stamp") == "$want" ]] && [[ -e $dest/$check ]]; then
        echo "[skip] $name: unpacked from ${sha:0:12}, stamp matches, $check present"
        return 0
    fi
    echo "[build] $name: $url"
    rm -f -- "$stamp"
    mkdir -p "$dl" "$TP/opt"
    if [[ ! -f $file ]]; then
        echo "  downloading $url"
        curl -fL --retry 5 -C - -sS -o "$file.part" "$url"
        mv "$file.part" "$file"
    fi
    have=$(sha256_of < "$file")
    [[ $have == "$sha" ]] || die "$name: $file has sha256 $have, the lock pins $sha.
  Delete $file and run again; if the server really changed the file, update
  the lock in its own commit."
    local tmp=$dest.partial
    [[ -e $tmp ]] && safe_rm "$tmp"
    mkdir -p "$tmp"
    tar -xaf "$file" -C "$tmp" --strip-components=1
    [[ -e $tmp/$check ]] || die "$name: $check not found in the unpacked archive"
    [[ -e $dest ]] && safe_rm "$dest"
    mv "$tmp" "$dest"
    printf '%s\n' "$want" > "$stamp.tmp"
    mv "$stamp.tmp" "$stamp"
}

for n in "${SELECTED[@]}"; do
    case ${F[$n.kind]} in
        archive)  do_archive "$n" ;;
        cmake)    do_cmake "$n" ;;
        orbslam3) do_orbslam3 "$n" ;;
        pip)      do_pip "$n" ;;
        source)   do_source "$n" ;;
    esac
done
echo "done: ${SELECTED[*]}"
echo "  CMake packages: -DCMAKE_PREFIX_PATH=$PREFIX"
echo "  Python tools:   $VENV/bin/python"
