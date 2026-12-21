#!/usr/bin/env bash
# Start-up services of the on-board computer (ARTI-H1). Uses sudo: run it yourself.
#
#   requirements/install-services.sh [--behavior DIR] [--bridge FILE] [--remove]
#
# Installs and enables three systemd units (requirements/systemd/):
#   humanoid-can           CAN interface of the ankle motors, up after boot (no frame is sent)
#   humanoid-zenoh-bridge  Zenoh-ROS 2 bridge, loopback only     (skipped when zenoh-bridge-ros2dds is not found)
#   humanoid-speech        speaker program                       (skipped when humanoid-behavior has no .venv)
# The controller is NOT started at boot and no unit for it exists: it homes the legs (moves the motors) when it
# starts, so an operator starts it by hand with the robot on the hanger.
#   --behavior DIR   humanoid-behavior checkout (default: next to this repository)
#   --bridge FILE    zenoh-bridge-ros2dds executable (default: the one on PATH)
#   --remove         disable and delete the three units
set -euo pipefail

REPO="$(cd "$(dirname "$0")/.." && pwd)"
BEHAVIOR="$(dirname "$REPO")/humanoid-behavior"
BRIDGE="$(command -v zenoh-bridge-ros2dds || true)"
REMOVE=0
while [[ $# -gt 0 ]]; do
    case "$1" in
        --behavior) BEHAVIOR="$(cd "$2" && pwd)"; shift 2 ;;
        --bridge) BRIDGE="$2"; shift 2 ;;
        --remove) REMOVE=1; shift ;;
        -h|--help) sed -n '2,16p' "$0"; exit 0 ;;
        *) echo "unknown option $1" >&2; exit 2 ;;
    esac
done

UNITS=(humanoid-can humanoid-zenoh-bridge humanoid-speech)
if [[ "$REMOVE" -eq 1 ]]; then
    for unit in "${UNITS[@]}"; do
        sudo systemctl disable --now "$unit.service" 2>/dev/null || true
        sudo rm -f "/etc/systemd/system/$unit.service"
    done
    sudo systemctl daemon-reload
    echo "removed: ${UNITS[*]}"
    exit 0
fi

CAN_IF="$(awk '/type: *cubemars/ {found=1} found && /device:/ {print $2; exit}' "$REPO/config/arti_h1/motor.yaml")"
CAN_IF="${CAN_IF:-can1}"

install_unit() {   # unit name
    sed -e "s|@USER@|$USER|g" -e "s|@REPO@|$REPO|g" -e "s|@BEHAVIOR@|$BEHAVIOR|g" -e "s|@BRIDGE@|$BRIDGE|g" \
        -e "s|@CAN_IF@|$CAN_IF|g" "$REPO/requirements/systemd/$1.service" |
        sudo tee "/etc/systemd/system/$1.service" >/dev/null
    INSTALLED+=("$1")
    echo "installed $1"
}

INSTALLED=()
install_unit humanoid-can
if [[ -n "$BRIDGE" && -x "$BRIDGE" ]]; then
    install_unit humanoid-zenoh-bridge
else
    echo "skipped humanoid-zenoh-bridge: zenoh-bridge-ros2dds not found (pass --bridge FILE)"
fi
if [[ -x "$BEHAVIOR/.venv/bin/humanoid-speech" ]]; then
    install_unit humanoid-speech
else
    echo "skipped humanoid-speech: $BEHAVIOR/.venv/bin/humanoid-speech not found (pass --behavior DIR)"
fi

sudo systemctl daemon-reload
for unit in "${INSTALLED[@]}"; do
    sudo systemctl enable "$unit.service"
done
echo "enabled: ${INSTALLED[*]}. Reboot, then check with: systemctl status ${INSTALLED[*]/%/.service}"
