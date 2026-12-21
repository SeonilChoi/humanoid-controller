#!/usr/bin/env bash
# One run of the on-board computer experiments that need nobody at the keyboard (run on the Jetson):
# pull, build, run, collect the output, push it as its own branch.
#
#   tools/jetson_run.sh [--no-pull] [--no-push] [--no-build] [--iahrs-read] [--lidar-ip ADDR] [--seconds S]
#
# MOVES NOTHING. It opens no motor and sends no motor command, uses no sudo, installs nothing and records no sound
# or picture. Steps (arti_h1/README.md, "On-board computer experiments"); a failed step does not stop the others:
#   env      what the computer is (kernel, L4T, CPU, memory, compiler, ROS 2 distribution, USB device ids, /dev links)
#   J1       tools/jetson_check.sh
#   J2       build into build/_jetson (plain CMake; needs ../humanoid-interfaces or a sourced ROS 2 workspace that
#            has humanoid_interfaces) and the host tests
#   J3       policy_bench
#   J4       loop_jitter (with tegrastats when it is there)
#   J6       imu_rate, only when /dev/Xsens is there
#   iahrs    only with --iahrs-read and only for the /dev/iAHRS* that are there: asks each leg IMU for its sync
#            settings and writes them down (tools/iahrs_setup read). It reads; it changes no setting.
# Left out on purpose: J5 (needs the speech program), J7 pad (by hand), J8 microphone (a recording), J9 (needs the
# operator PC), J10 (sudo), and everything that opens a motor.
#
# The output goes to build/jetson_results/<time>/ (text only). With push it becomes one commit on a new branch
# jetson-results-<time> of this repository's remote: only those text files, home paths shortened to ~, no network
# addresses, no host name. Nothing else is committed and the checked-out branch is not touched.
#   --no-pull     do not update the checkout first (the pull is fast-forward only and skipped when files are changed)
#   --no-push     keep the results here; the last lines say where
#   --no-build    use the build that is already in build/_jetson
#   --lidar-ip    passed to jetson_check.sh (ping the LiDAR)
#   --seconds S   length of loop_jitter and imu_rate (default 60)
# Exit code: 0 when every step that ran passed, 1 otherwise, 2 on a usage error.

set -u

PULL=1
PUSH=1
BUILD=1
IAHRS_READ=0
LIDAR_IP=""
SECONDS_RUN=60
ARGS=("$@")
while [[ $# -gt 0 ]]; do
    case "$1" in
        --no-pull) PULL=0; shift ;;
        --no-push) PUSH=0; shift ;;
        --no-build) BUILD=0; shift ;;
        --iahrs-read) IAHRS_READ=1; shift ;;
        --lidar-ip) LIDAR_IP="${2:?--lidar-ip needs an address}"; shift 2 ;;
        --seconds) SECONDS_RUN="${2:?--seconds needs a number}"; shift 2 ;;
        -h|--help) sed -n '2,30p' "$0"; exit 0 ;;
        *) echo "unknown option $1" >&2; exit 2 ;;
    esac
done

REPO="$(cd "$(dirname "$0")/.." && pwd)"
cd "$REPO" || exit 2

# ---- pull (fast-forward only), then start again when this script itself changed --------------------------------------
if [[ $PULL -eq 1 && -z "${JETSON_RUN_PULLED:-}" ]]; then
    before="$(git hash-object "$0" 2>/dev/null)"
    if [[ -n "$(git status --porcelain --untracked-files=no)" ]]; then
        echo "[jetson_run] changed files in the checkout: not pulling"
    elif git pull --ff-only; then
        if [[ "$(git hash-object "$0" 2>/dev/null)" != "$before" ]]; then
            echo "[jetson_run] the script was updated: starting again"
            JETSON_RUN_PULLED=1 exec "$0" "${ARGS[@]}"
        fi
    else
        echo "[jetson_run] pull failed: going on with what is here"
    fi
    if [[ -d "$REPO/../humanoid-interfaces/.git" ]]; then
        (cd "$REPO/../humanoid-interfaces" && [[ -z "$(git status --porcelain --untracked-files=no)" ]] &&
            git pull --ff-only) || echo "[jetson_run] humanoid-interfaces not pulled"
    fi
fi

STAMP="$(date -u +%Y%m%d-%H%M%S)"
OUT="$REPO/build/jetson_results/$STAMP"
BUILD_DIR="$REPO/build/_jetson"
RUN_DIR="$REPO/build"          # relative paths in the yaml files resolve from build/
mkdir -p "$OUT" || exit 2
SUMMARY="$OUT/summary.txt"
FAILED=0

{
    echo "jetson_run $STAMP (UTC)"
    echo "commit $(git rev-parse HEAD 2>/dev/null) $(git rev-parse --abbrev-ref HEAD 2>/dev/null)"
    [[ -n "$(git status --porcelain --untracked-files=no)" ]] && echo "checkout has changed files"
    if [[ -d "$REPO/../humanoid-interfaces/.git" ]]; then
        echo "humanoid-interfaces $(git -C "$REPO/../humanoid-interfaces" rev-parse HEAD 2>/dev/null)"
    fi
    echo
    printf '%-8s %-6s %s\n' step result "last line"
} > "$SUMMARY"

# step NAME SECONDS COMMAND...: runs in RUN_DIR with a time limit, output to <OUT>/<NAME>.log
step() {
    local name="$1" limit="$2"
    shift 2
    echo "[jetson_run] $name: $*"
    (cd "$RUN_DIR" && timeout --signal=INT --kill-after=10 "$limit" "$@") > "$OUT/$name.log" 2>&1
    local code=$?
    local result="PASS"
    if [[ $code -eq 124 || $code -eq 137 ]]; then
        result="TIME"
    elif [[ $code -ne 0 ]]; then
        result="FAIL($code)"
    fi
    [[ "$result" != "PASS" ]] && FAILED=1
    printf '%-8s %-6s %s\n' "$name" "$result" "$(grep -v '^[[:space:]]*$' "$OUT/$name.log" | tail -n 1 | cut -c1-150)" \
        | tee -a "$SUMMARY"
    return $code
}

skip() {
    printf '%-8s %-6s %s\n' "$1" "SKIP" "$2" | tee -a "$SUMMARY"
}

# ---- env: what this computer is (no host name, no addresses) ---------------------------------------------------------
{
    echo "kernel:   $(uname -srm)"
    echo "l4t:      $(head -n 1 /etc/nv_tegra_release 2>/dev/null || echo none)"
    echo "model:    $( (tr -d '\0' < /proc/device-tree/model) 2>/dev/null || echo unknown)"
    echo "os:       $(. /etc/os-release 2>/dev/null && echo "$PRETTY_NAME")"
    echo "cpus:     $(nproc)"
    echo "memory:   $(awk '/MemTotal/ {printf "%.1f GB", $2 / 1048576}' /proc/meminfo)"
    echo "disk:     $(df -h --output=avail "$REPO" 2>/dev/null | tail -n 1 | tr -d ' ') free"
    echo "governor: $(cat /sys/devices/system/cpu/cpu0/cpufreq/scaling_governor 2>/dev/null || echo unknown)"
    echo "nvpmodel: $(nvpmodel -q 2>/dev/null | head -n 1 || echo unknown)"
    echo "g++:      $(g++ --version 2>/dev/null | head -n 1)"
    echo "cmake:    $(cmake --version 2>/dev/null | head -n 1)"
    echo "python3:  $(python3 --version 2>&1)"
    echo "ROS_DISTRO: ${ROS_DISTRO:-not sourced}"
    echo "ros installed: $(ls /opt/ros 2>/dev/null | tr '\n' ' ')"
    echo "colcon:   $(command -v colcon > /dev/null && echo yes || echo no)"
    echo "onnxruntime: $(ls "$HOME"/.local/lib/libonnxruntime.so* /usr/local/lib/libonnxruntime.so* /usr/lib/*/libonnxruntime.so* 2>/dev/null | head -n 1 || true)"
    echo "tegrastats: $(command -v tegrastats > /dev/null && echo yes || echo no)"
    echo
    echo "usb devices (vendor:product name):"
    lsusb 2>/dev/null | sed -E 's/^Bus [0-9]+ Device [0-9]+: ID //' | sort
    echo
    echo "device links:"
    for dev in /dev/Unitree /dev/CANable /dev/Xsens /dev/esp32_safety /dev/iAHRS* /dev/ttyUSB* /dev/ttyACM*; do
        [[ -e "$dev" ]] && echo "  $dev -> $(readlink -f "$dev")"
    done
    echo
    echo "serial adapters by usb port (for the udev rules):"
    for tty in /sys/class/tty/ttyUSB* /sys/class/tty/ttyACM*; do
        [[ -e "$tty" ]] || continue
        port="$(basename "$(dirname "$(readlink -f "$tty/device")")" 2>/dev/null)"
        usbdev="$(readlink -f "$tty/device/../..")"
        echo "  $(basename "$tty") port ${port%%:*} id $(cat "$usbdev/idVendor" 2>/dev/null):$(cat "$usbdev/idProduct" 2>/dev/null) $(cat "$usbdev/product" 2>/dev/null)"
    done
} > "$OUT/env.txt" 2>&1
printf '%-8s %-6s %s\n' env "DONE" "$(sed -n 2p "$OUT/env.txt")" | tee -a "$SUMMARY"

# ---- J1 ------------------------------------------------------------------------------------------------------------
check_args=()
[[ -n "$LIDAR_IP" ]] && check_args+=(--lidar-ip "$LIDAR_IP")
step J1 120 "$REPO/tools/jetson_check.sh" "${check_args[@]}"

# ---- J2: build and host tests ----------------------------------------------------------------------------------------
BUILT=0
if [[ $BUILD -eq 1 ]]; then
    cmake_args=(-S "$REPO" -B "$BUILD_DIR" -DCMAKE_BUILD_TYPE=Release -DHUMANOID_CONTROLLER_ROS2=OFF)
    if step J2cfg 300 cmake "${cmake_args[@]}" && step J2build 3600 cmake --build "$BUILD_DIR" -j "$(nproc)"; then
        BUILT=1
    fi
elif [[ -d "$BUILD_DIR/tools" ]]; then
    BUILT=1
    skip J2build "--no-build: using $BUILD_DIR"
fi

if [[ $BUILT -eq 1 ]]; then
    step J2test 600 bash -c "cd '$BUILD_DIR' && ctest --output-on-failure"
    step J2py 120 python3 "$REPO/tests/test_i3_link_check.py"
else
    skip J2test "no build"
fi

TOOLS="$BUILD_DIR/tools"
ROBOT="../config/arti_h1/robot_olaf.yaml"
SAFETY="../config/arti_h1/safety_link.yaml"

# ---- J3, J4 ----------------------------------------------------------------------------------------------------------
if [[ -x "$TOOLS/policy_bench" ]]; then
    step J3 600 "$TOOLS/policy_bench" "$ROBOT" --out "$OUT/policy_bench.csv"
else
    skip J3 "policy_bench was not built"
fi

if [[ -x "$TOOLS/loop_jitter" ]]; then
    STATS_PID=""
    if command -v tegrastats > /dev/null; then
        tegrastats --interval 1000 --logfile "$OUT/tegrastats_J4.log" > /dev/null 2>&1 &
        STATS_PID=$!
    fi
    step J4 $((SECONDS_RUN + 120)) "$TOOLS/loop_jitter" "$ROBOT" "$SAFETY" --seconds "$SECONDS_RUN" \
        --out "$OUT/loop_idle.csv"
    [[ -n "$STATS_PID" ]] && kill "$STATS_PID" 2>/dev/null
else
    skip J4 "loop_jitter was not built"
fi

# ---- J6: body IMU rate (opens only the IMU) ---------------------------------------------------------------------------
if [[ ! -e /dev/Xsens ]]; then
    skip J6 "/dev/Xsens is not there"
elif [[ -x "$TOOLS/imu_rate" ]]; then
    step J6 $((SECONDS_RUN + 60)) "$TOOLS/imu_rate" ../config/arti_h1/sensor.yaml "$ROBOT" --seconds "$SECONDS_RUN"
else
    skip J6 "imu_rate was not built"
fi

# ---- leg IMUs: read the sync settings (asked for with --iahrs-read; changes nothing) ----------------------------------
if [[ $IAHRS_READ -eq 0 ]]; then
    skip iahrs "not asked for (--iahrs-read)"
elif [[ ! -x "$TOOLS/iahrs_setup" ]]; then
    skip iahrs "iahrs_setup was not built"
else
    found=0
    for dev in /dev/iAHRS*; do
        [[ -e "$dev" ]] || continue
        found=1
        name="$(basename "$dev")"
        step "$name" 60 "$TOOLS/iahrs_setup" read "$dev" --baud 115200 --record "$OUT/${name}_before.txt"
    done
    [[ $found -eq 0 ]] && skip iahrs "no /dev/iAHRS* is there"
fi

# ---- tidy: text only, home paths shortened ---------------------------------------------------------------------------
find "$OUT" -type f -size +5M -print0 | while IFS= read -r -d '' big; do
    echo "left out of the push (over 5 MB): $(basename "$big")" >> "$SUMMARY"
    mv "$big" "$big.local"
done
find "$OUT" -type f ! -name '*.local' -print0 | xargs -0 -r grep -Il . | while IFS= read -r file; do
    sed -i "s|$HOME|~|g" "$file"
done

echo
echo "================ summary ================"
cat "$SUMMARY"
echo "========================================="
echo "results: $OUT"

# ---- push: one commit with only the result files, on its own branch --------------------------------------------------
if [[ $PUSH -eq 1 ]]; then
    BRANCH="jetson-results-$STAMP"
    INDEX="$(mktemp)"
    rm -f "$INDEX"
    pushed=0
    files="$(cd "$REPO" && find "build/jetson_results/$STAMP" -type f ! -name '*.local')"
    if (
        cd "$REPO" || exit 1
        export GIT_INDEX_FILE="$INDEX"
        while IFS= read -r file; do
            blob="$(git hash-object -w "$file")" || exit 1
            git update-index --add --cacheinfo "100644,$blob,jetson_results/$STAMP/${file#build/jetson_results/"$STAMP"/}" || exit 1
        done <<< "$files"
        tree="$(git write-tree)" || exit 1
        commit="$(git -c user.name="${GIT_AUTHOR_NAME:-jetson}" -c user.email="${GIT_AUTHOR_EMAIL:-jetson@localhost}" \
            commit-tree "$tree" -m "Jetson results $STAMP")" || exit 1
        git push origin "$commit:refs/heads/$BRANCH"
    ); then
        pushed=1
    fi
    rm -f "$INDEX"
    if [[ $pushed -eq 1 ]]; then
        echo "pushed: branch $BRANCH"
    else
        echo "NOT pushed (no push access from here?). The results are in $OUT; send summary.txt and the logs another way."
    fi
fi

exit $FAILED
