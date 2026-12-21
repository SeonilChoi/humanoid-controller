#!/usr/bin/env bash
# On-board computer check for ARTI-H1 (run on the Jetson). Reads only: no sudo, no motor command, nothing installed.
#
#   tools/jetson_check.sh [--lidar-ip ADDR] [--mic [ALSA_DEVICE]] [--out FILE]
#
# One line per item: OK, FAIL, WARN (works but worth a look) or SKIP (the part is not connected or not asked for).
#   --lidar-ip ADDR   ping the LiDAR at this address (the address is set on the LiDAR; none is assumed here)
#   --mic [DEVICE]    record 5 s from the microphone (default ALSA device, or DEVICE such as plughw:2,0) and check
#                     that the recording is not silent. The file stays in the current directory.
#   --out FILE        also write the report to FILE
# Exit code: 0 when no item failed, 1 otherwise.

set -u

LIDAR_IP=""
MIC=0
MIC_DEVICE=""
OUT=""
while [[ $# -gt 0 ]]; do
    case "$1" in
        --lidar-ip) LIDAR_IP="${2:?--lidar-ip needs an address}"; shift 2 ;;
        --mic)
            MIC=1; shift
            if [[ $# -gt 0 && "$1" != --* ]]; then MIC_DEVICE="$1"; shift; fi ;;
        --out) OUT="${2:?--out needs a file}"; shift 2 ;;
        -h|--help) sed -n '2,12p' "$0"; exit 0 ;;
        *) echo "unknown option $1" >&2; exit 2 ;;
    esac
done

REPO="$(cd "$(dirname "$0")/.." && pwd)"
FAILS=0
WARNS=0
[[ -n "$OUT" ]] && : > "$OUT"

say() {
    echo "$1"
    if [[ -n "$OUT" ]]; then echo "$1" >> "$OUT"; fi
}
ok()   { say "$(printf 'OK    %-28s %s' "$1" "$2")"; }
fail() { say "$(printf 'FAIL  %-28s %s' "$1" "$2")"; FAILS=$((FAILS + 1)); }
warn() { say "$(printf 'WARN  %-28s %s' "$1" "$2")"; WARNS=$((WARNS + 1)); }
skip() { say "$(printf 'SKIP  %-28s %s' "$1" "$2")"; }
head_line() { say ""; say "== $1"; }
have() { command -v "$1" >/dev/null 2>&1; }

# ---- computer -------------------------------------------------------------------------------------------------------
head_line "computer"
ok "kernel" "$(uname -srm)"
if [[ -r /etc/nv_tegra_release ]]; then
    ok "L4T" "$(head -1 /etc/nv_tegra_release | cut -c1-60)"
else
    warn "L4T" "/etc/nv_tegra_release not found: this is not a Jetson"
fi
if [[ -r /proc/device-tree/model ]]; then ok "model" "$(tr -d '\0' < /proc/device-tree/model)"; fi
ok "cpus" "$(nproc) online"
ok "memory" "$(awk '/MemTotal/ {t=$2} /MemAvailable/ {a=$2} END {printf "%.1f GB total, %.1f GB free", t/1048576, a/1048576}' /proc/meminfo)"
DISK_FREE_KB="$(df -Pk "$HOME" | awk 'NR==2 {print $4}')"
if [[ "${DISK_FREE_KB:-0}" -ge 4194304 ]]; then
    ok "disk ($HOME)" "$((DISK_FREE_KB / 1048576)) GB free"
else
    warn "disk ($HOME)" "$((${DISK_FREE_KB:-0} / 1048576)) GB free (under 4 GB)"
fi
GOVERNOR_FILE=/sys/devices/system/cpu/cpu0/cpufreq/scaling_governor
if [[ -r "$GOVERNOR_FILE" ]]; then
    GOVERNOR="$(cat "$GOVERNOR_FILE")"
    if [[ "$GOVERNOR" == "performance" ]]; then ok "cpu governor" "$GOVERNOR"
    else warn "cpu governor" "$GOVERNOR (timing tests are steadier with performance)"; fi
else
    skip "cpu governor" "no cpufreq"
fi
if have nvpmodel; then
    MODE="$(nvpmodel -q 2>/dev/null | head -1)"
    if [[ -n "$MODE" ]]; then ok "power mode" "$MODE"; else warn "power mode" "nvpmodel -q needs sudo: run it yourself"; fi
else
    skip "power mode" "no nvpmodel"
fi
TEMP_MAX=0
for zone in /sys/class/thermal/thermal_zone*/temp; do
    [[ -r "$zone" ]] || continue
    value="$(cat "$zone" 2>/dev/null || echo 0)"
    [[ "$value" =~ ^[0-9]+$ ]] && [[ "$value" -gt "$TEMP_MAX" ]] && TEMP_MAX="$value"
done
if [[ "$TEMP_MAX" -gt 0 ]]; then ok "temperature" "$((TEMP_MAX / 1000)) C (hottest zone)"; fi

# ---- build environment ----------------------------------------------------------------------------------------------
head_line "build environment (README Setup)"
for tool in g++ cmake make git pkg-config; do
    if have "$tool"; then ok "$tool" "$("$tool" --version 2>/dev/null | head -1)"; else fail "$tool" "not installed"; fi
done
if pkg-config --exists yaml-cpp 2>/dev/null; then ok "yaml-cpp" "$(pkg-config --modversion yaml-cpp)"; else fail "yaml-cpp" "libyaml-cpp-dev missing"; fi
if pkg-config --exists eigen3 2>/dev/null; then ok "eigen3" "$(pkg-config --modversion eigen3)"; else fail "eigen3" "libeigen3-dev missing"; fi
if pkg-config --exists libusb-1.0 2>/dev/null; then ok "libusb-1.0" "$(pkg-config --modversion libusb-1.0)"; else fail "libusb-1.0" "libusb-1.0-0-dev missing"; fi
PINOCCHIO=""
for prefix in "$HOME/.local" /opt/openrobots /usr/local /usr; do
    if compgen -G "$prefix/lib*/cmake/pinocchio/pinocchioConfig.cmake" >/dev/null ||
       compgen -G "$prefix/lib/*/cmake/pinocchio/pinocchioConfig.cmake" >/dev/null; then PINOCCHIO="$prefix"; break; fi
done
if [[ -n "$PINOCCHIO" ]]; then ok "pinocchio" "$PINOCCHIO"; else fail "pinocchio" "pinocchioConfig.cmake not found"; fi
if [[ -r "$HOME/.local/include/onnxruntime_cxx_api.h" ]] && compgen -G "$HOME/.local/lib/libonnxruntime.so*" >/dev/null; then
    ok "onnxruntime" "$(cat "$HOME/.local/VERSION_NUMBER" 2>/dev/null || echo "in $HOME/.local")"
else
    fail "onnxruntime" "not in $HOME/.local (README Setup step 3)"
fi
case ":${LD_LIBRARY_PATH:-}:" in
    *":$HOME/.local/lib:"*) ok "LD_LIBRARY_PATH" "has $HOME/.local/lib" ;;
    *) warn "LD_LIBRARY_PATH" "$HOME/.local/lib is not in it (README Setup step 4)" ;;
esac
if [[ -n "${ROS_DISTRO:-}" ]] && have ros2; then
    ok "ROS 2" "$ROS_DISTRO (sourced)"
elif compgen -G "/opt/ros/*/setup.bash" >/dev/null; then
    warn "ROS 2" "installed ($(ls /opt/ros | tr '\n' ' ')) but not sourced in this shell"
else
    fail "ROS 2" "nothing in /opt/ros"
fi
if have colcon; then ok "colcon" "found"; else warn "colcon" "not found (needed for the ROS 2 build)"; fi

# ---- CAN ------------------------------------------------------------------------------------------------------------
head_line "CAN"
for module in slcan gs_usb; do
    if lsmod 2>/dev/null | grep -q "^${module}\b"; then ok "module $module" "loaded"
    elif modinfo "$module" >/dev/null 2>&1; then warn "module $module" "installed, not loaded"
    else fail "module $module" "not installed (README Troubleshooting)"; fi
done
if have slcand; then ok "slcand" "found"; else fail "slcand" "can-utils missing"; fi
CAN_IF="$(awk '/type: *cubemars/ {found=1} found && /device:/ {print $2; exit}' "$REPO/config/arti_h1/motor.yaml" 2>/dev/null)"
CAN_IF="${CAN_IF:-can1}"
if ip link show "$CAN_IF" >/dev/null 2>&1; then
    if ip link show "$CAN_IF" | grep -q "UP"; then ok "interface $CAN_IF" "up"; else warn "interface $CAN_IF" "exists, down"; fi
else
    skip "interface $CAN_IF" "not there (CAN adapter unplugged, or slcand not started)"
fi

# ---- devices --------------------------------------------------------------------------------------------------------
head_line "devices"
if [[ -r /etc/udev/rules.d/99-humanoid-controller.rules ]]; then ok "udev rules" "installed"
else fail "udev rules" "run requirements/udev-rules.sh (it uses sudo)"; fi
device() {   # name, path
    if [[ -e "$2" ]]; then
        if [[ -r "$2" && -w "$2" ]]; then ok "$1" "$2 -> $(readlink -f "$2")"; else fail "$1" "$2 is not readable and writable"; fi
    else
        skip "$1" "$2 not there (unplugged?)"
    fi
}
device "motor bus (RS-485)" /dev/Unitree
device "CAN adapter" /dev/CANable
device "body IMU" /dev/Xsens
device "safety board" /dev/esp32_safety
usb() {   # name, vendor[:product]
    if ! have lsusb; then skip "$1" "no lsusb"; return; fi
    local line
    line="$(lsusb -d "$2" 2>/dev/null | head -1)"
    if [[ -n "$line" ]]; then ok "$1" "${line#*ID }"; else skip "$1" "USB $2 not there (unplugged?)"; fi
}
usb "pad receiver (F710)" 046d:c21f
usb "depth camera (Orbbec)" 2bc5:
usb "microphone (ReSpeaker)" 2886:
if have arecord; then
    CARDS="$(arecord -l 2>/dev/null | grep -c '^card')"
    if [[ "$CARDS" -gt 0 ]]; then ok "capture devices" "$CARDS: $(arecord -l 2>/dev/null | grep '^card' | sed 's/, device.*//' | tr '\n' ';')"
    else skip "capture devices" "none"; fi
else
    warn "capture devices" "arecord missing (alsa-utils)"
fi
if [[ -n "$LIDAR_IP" ]]; then
    if ping -c 3 -W 1 "$LIDAR_IP" >/dev/null 2>&1; then ok "LiDAR" "$LIDAR_IP answers ping"; else fail "LiDAR" "$LIDAR_IP does not answer ping"; fi
else
    skip "LiDAR" "pass --lidar-ip ADDR"
fi

# ---- microphone recording -------------------------------------------------------------------------------------------
if [[ "$MIC" -eq 1 ]]; then
    head_line "microphone (5 s recording: speak or clap)"
    WAV="./mic_check_$(date +%Y%m%d_%H%M%S).wav"
    ARGS=(-q -d 5 -f S16_LE -r 16000 -c 1)
    [[ -n "$MIC_DEVICE" ]] && ARGS=(-D "$MIC_DEVICE" "${ARGS[@]}")
    if ! have arecord; then
        fail "recording" "arecord missing (alsa-utils)"
    elif arecord "${ARGS[@]}" "$WAV" 2>/dev/null && [[ -s "$WAV" ]]; then
        PEAK="$(python3 - "$WAV" <<'PY'
import struct, sys, wave
with wave.open(sys.argv[1], "rb") as w:
    raw = w.readframes(w.getnframes())
samples = struct.unpack("<%dh" % (len(raw) // 2), raw[: len(raw) // 2 * 2])
print(max((abs(s) for s in samples), default=0))
PY
)"
        if [[ "${PEAK:-0}" -ge 328 ]]; then ok "recording" "$WAV, peak $PEAK / 32767"
        else fail "recording" "$WAV is silent (peak ${PEAK:-0} / 32767)"; fi
    else
        fail "recording" "arecord failed${MIC_DEVICE:+ on $MIC_DEVICE}"
    fi
fi

say ""
say "$FAILS failed, $WARNS warnings"
[[ "$FAILS" -eq 0 ]]
