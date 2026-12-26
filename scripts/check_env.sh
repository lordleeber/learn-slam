#!/usr/bin/env bash
# check_env.sh — inventory of this machine for docs/baseline.md.
#
# Every value comes from a command run now (Phase 0: measure, don't recall).
# Output is a Markdown section you can paste into docs/baseline.md as is.
# A tool that is not installed is reported as 未偵測到, never guessed; a
# probe that hangs is cut off after CHECK_ENV_TIMEOUT seconds (default 10)
# and reported as 逾時. The script itself always exits 0 unless it is broken.
#
# Usage: scripts/check_env.sh            (prints to stdout)
#        scripts/check_env.sh > /tmp/env.md
# Env: CHECK_ENV_TIMEOUT, CHECK_ENV_ROS_ROOT (default /opt/ros),
#      CHECK_ENV_ROS_ARCHIVE (default <repo>/third_party/opt/ros2: the ROS 2
#      binary archive setup_third_party.sh unpacks, step-3),
#      CHECK_ENV_CUDA_ROOT (default /usr/local/cuda)
set -euo pipefail

TMO=${CHECK_ENV_TIMEOUT:-10}
ROS_ROOT=${CHECK_ENV_ROS_ROOT:-/opt/ros}
CUDA_ROOT=${CHECK_ENV_CUDA_ROOT:-/usr/local/cuda}
REPO=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
ROS_ARCHIVE=${CHECK_ENV_ROS_ARCHIVE:-$REPO/third_party/opt/ros2}
NOTFOUND=未偵測到

# run_probe CMD... : prints the command's stdout; on timeout prints a marker.
# `timeout` puts the command in its own process group and signals the whole
# group, so a probe that forks (nvidia-smi talking to the driver) cannot
# leave a child behind holding our pipe open.
# A command that exits non-zero prints "__FAIL__ <rc>" and its first line:
# nvidia-smi without a loaded driver prints its error on stdout, and that
# text must not end up in the table as if it were the GPU's name.
run_probe() {
    local out rc=0
    out=$(timeout --kill-after=2 "$TMO" "$@" 2>/dev/null) || rc=$?
    if ((rc == 124 || rc == 137)); then
        echo "__TIMEOUT__"
    elif ((rc != 0)); then
        printf '__FAIL__ %s %s' "$rc" "$(head -n1 <<< "$out")"
    else
        printf '%s' "$out"
    fi
}
failed() { [[ $1 == __FAIL__* ]]; }
fail_text() {  # probe-output tool -> "tool 失敗（exit N）：first line"
    local rest=${1#__FAIL__ } rc
    rc=${rest%% *}
    rest=${rest#"$rc"}
    printf '%s 失敗（exit %s）%s' "$2" "$rc" "${rest:+：${rest# }}"
}

# cell TEXT : make TEXT safe for one Markdown table cell
cell() { local s=${1//|/\\|}; s=${s//$'\n'/; }; printf '%s' "${s:-$NOTFOUND}"; }

row() { printf '| %s | %s | %s |\n' "$1" "$(cell "$3")" "$(cell "$2")"; }  # label value how

timed_out() { [[ $1 == "__TIMEOUT__" ]]; }
tmo_text="逾時（${TMO} 秒內沒有回應）"

# ---- OS / kernel / CPU / RAM / disk ---------------------------------------
os=$NOTFOUND
if [[ -r /etc/os-release ]]; then os=$(. /etc/os-release && echo "${PRETTY_NAME:-$NAME}"); fi
kernel=$(uname -r)
# "|| x=" on these: a missing tool must give an empty value, not end the
# script through set -e / pipefail (minimal containers have no lscpu).
cpu_model=$(LC_ALL=C lscpu 2>/dev/null | sed -n 's/^Model name:[[:space:]]*//p' | head -n1) || cpu_model=
cpu="${cpu_model:-$NOTFOUND}（$(nproc) 個邏輯核心）"
mem_kb=$(sed -n 's/^MemTotal:[[:space:]]*\([0-9]*\) kB/\1/p' /proc/meminfo)
ram=$(awk -v k="$mem_kb" 'BEGIN { printf "%.1f GiB", k / 1048576 }')
disk=$(df -h --output=avail,size "$REPO" 2>/dev/null | tail -n1 | awk '{ print $1 " 可用 / " $2 }') || disk=

# ---- GPU / driver / CUDA ----------------------------------------------------
gpu=$NOTFOUND vram=$NOTFOUND driver=$NOTFOUND cuda=$NOTFOUND driver_cuda=
if command -v nvidia-smi >/dev/null 2>&1; then
    q=$(run_probe nvidia-smi --query-gpu=name,memory.total,driver_version --format=csv,noheader)
    if timed_out "$q"; then
        gpu=$tmo_text vram=$tmo_text driver=$tmo_text
    elif failed "$q"; then
        gpu=$(fail_text "$q" nvidia-smi)
    elif [[ -n $q ]]; then
        # one line per GPU: "<name>, <memory.total>, <driver_version>"
        gpu=$(awk -F', ' '{ print $1 }' <<< "$q" | paste -sd ';' -)
        vram=$(awk -F', ' '{ print $2 }' <<< "$q" | paste -sd ';' -)
        driver=$(awk -F', ' '{ print $3 }' <<< "$q" | sort -u | paste -sd ';' -)
        # The banner's "CUDA Version" is the newest CUDA the DRIVER supports,
        # not the toolkit that is installed; reported separately below.
        banner=$(run_probe nvidia-smi)
        failed "$banner" && banner=
        driver_cuda=$(sed -n 's/.*CUDA Version: *\([0-9.]*\).*/\1/p' <<< "$banner" | head -n1)
    else
        gpu="nvidia-smi 沒有輸出（driver 未載入？）" vram=$NOTFOUND driver=$NOTFOUND
    fi
fi
nvcc_bin=$(command -v nvcc 2>/dev/null) || nvcc_bin=
[[ -z $nvcc_bin && -x $CUDA_ROOT/bin/nvcc ]] && nvcc_bin=$CUDA_ROOT/bin/nvcc
toolkit=
if [[ -n $nvcc_bin ]]; then
    v=$(run_probe "$nvcc_bin" --version)
    if timed_out "$v"; then toolkit=$tmo_text
    elif failed "$v"; then toolkit=$(fail_text "$v" nvcc)
    else toolkit=$(sed -n 's/.*release \([0-9.]*\).*/\1/p' <<< "$v" | head -n1); fi
fi
if [[ -n $toolkit || -n $driver_cuda ]]; then
    cuda="toolkit（nvcc）：${toolkit:-$NOTFOUND}；driver 支援上限：${driver_cuda:-$NOTFOUND}"
fi

# ---- ROS 2 / Gazebo ---------------------------------------------------------
installed_ros=$(ls -1 "$ROS_ROOT" 2>/dev/null | paste -sd ',' -) || installed_ros=
ros=$NOTFOUND
if [[ -n ${ROS_DISTRO:-} ]]; then
    ros="${ROS_DISTRO}（目前 shell 已 source）"
elif [[ -n $installed_ros ]]; then
    ros="${installed_ros}（裝在 $ROS_ROOT，目前 shell 未 source）"
fi
if [[ -f $ROS_ARCHIVE/setup.bash ]]; then
    # the distro as the archive itself sets it (ros_environment's env hook)
    hook=$ROS_ARCHIVE/share/ros_environment/environment/1.ros_distro.sh
    arc=
    if [[ -f $hook ]]; then arc=$(sed -n 's/^export ROS_DISTRO=//p' "$hook" | head -n1); fi
    arc="${arc:-版本不明}（二進位包，$ROS_ARCHIVE）"
    if [[ $ros == "$NOTFOUND" ]]; then ros=$arc; else ros="$ros；$arc"; fi
fi
gz=$NOTFOUND
if command -v gz >/dev/null 2>&1; then
    v=$(run_probe gz sim --version)
    if timed_out "$v"; then gz=$tmo_text
    elif failed "$v"; then gz=$(fail_text "$v" "gz sim")
    else gz=$(head -n1 <<< "$v"); fi
fi

# ---- toolchain --------------------------------------------------------------
first_line() {  # cmd... : first line of --version output, or NOTFOUND
    command -v "$1" >/dev/null 2>&1 || { echo "$NOTFOUND"; return; }
    local v
    v=$(run_probe "$@")
    if timed_out "$v"; then echo "$tmo_text"
    elif failed "$v"; then fail_text "$v" "$1"
    else head -n1 <<< "$v"; fi
}
pkg_version() {
    local v
    v=$(dpkg-query -W -f='${Version}' "$1" 2>/dev/null) || v=
    echo "${v:-$NOTFOUND}"
}

echo "### 環境盤點（scripts/check_env.sh，$(date -u '+%Y-%m-%d %H:%M UTC')）"
echo
echo "| 項目 | 查法 | 結果 |"
echo "|---|---|---|"
row "OS" "$os" "/etc/os-release"
row "Kernel" "$kernel" "uname -r"
row "CPU" "$cpu" "lscpu, nproc"
row "RAM" "$ram" "/proc/meminfo MemTotal"
row "Disk（repo 所在分割區）" "$disk" "df -h"
row "GPU" "$gpu" "nvidia-smi --query-gpu=name"
row "VRAM" "$vram" "nvidia-smi --query-gpu=memory.total"
row "NVIDIA driver" "$driver" "nvidia-smi --query-gpu=driver_version"
row "CUDA" "$cuda" "nvcc --version；nvidia-smi 標頭"
row "ROS 2" "$ros" "\$ROS_DISTRO，ls $ROS_ROOT，third_party/opt/ros2"
row "Gazebo" "$gz" "gz sim --version"
row "gcc" "$(first_line gcc --version)" "gcc --version"
row "g++" "$(first_line g++ --version)" "g++ --version"
row "CMake" "$(first_line cmake --version)" "cmake --version"
row "Python" "$(first_line python3 --version)" "python3 --version"
row "git" "$(first_line git --version)" "git --version"
row "Eigen3（apt）" "$(pkg_version libeigen3-dev)" "dpkg-query libeigen3-dev"
row "OpenCV（apt）" "$(pkg_version libopencv-dev)" "dpkg-query libopencv-dev"
