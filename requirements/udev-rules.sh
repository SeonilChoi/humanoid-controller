#!/usr/bin/env bash
set -euo pipefail

# Stable /dev names and permissions for the robot PC (Jetson Orin, layout of 2026-12-22):
#   /dev/CANable, /dev/Unitree, /dev/Xsens, /dev/iAHRS0..7 (+ lowercase /dev/iahrs0..7), /dev/gemini0_depth|color,
#   ALSA card "respeaker" (hw:respeaker), F710 over libusb, and the Unitree L2 lidar on eno1 (192.168.1.2/24).
cat << 'EOF' | sudo tee /etc/udev/rules.d/99-humanoid-controller.rules
ACTION=="add", KERNEL=="ttyACM*", SUBSYSTEM=="tty", ATTRS{idVendor}=="16d0", ATTRS{idProduct}=="117e", ATTRS{serial}=="2061317B5230", MODE="0666", SYMLINK+="CANable"
KERNEL=="ttyUSB*", ATTRS{idVendor}=="0403", ATTRS{idProduct}=="6014", ATTRS{serial}=="FTBW2W11", MODE="0666", SYMLINK+="Unitree"
KERNEL=="ttyUSB*", ATTRS{idVendor}=="2639", MODE="0666", SYMLINK+="Xsens"
ACTION=="add", SUBSYSTEM=="usb-serial", ATTR{latency_timer}="1"

# iAHRS IMUs (CP2102, all with serial 0001): named by USB port, so keep each IMU on its port.
# Ports of the Jetson hub tree: 1-2.4.x = hub B (2.4.4 its sub-hub), 1-2.2.x = hub A (2.2.4 its sub-hub, with the camera).
# Check a port with: udevadm info -q property -n /dev/ttyUSBx | grep ID_PATH
KERNEL=="ttyUSB*", KERNELS=="1-2.4.1", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", MODE="0666", SYMLINK+="iAHRS0 iahrs0"
KERNEL=="ttyUSB*", KERNELS=="1-2.4.2", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", MODE="0666", SYMLINK+="iAHRS1 iahrs1"
KERNEL=="ttyUSB*", KERNELS=="1-2.4.3", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", MODE="0666", SYMLINK+="iAHRS2 iahrs2"
KERNEL=="ttyUSB*", KERNELS=="1-2.4.4.1", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", MODE="0666", SYMLINK+="iAHRS3 iahrs3"
KERNEL=="ttyUSB*", KERNELS=="1-2.2.1", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", MODE="0666", SYMLINK+="iAHRS4 iahrs4"
KERNEL=="ttyUSB*", KERNELS=="1-2.2.2", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", MODE="0666", SYMLINK+="iAHRS5 iahrs5"
KERNEL=="ttyUSB*", KERNELS=="1-2.2.3", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", MODE="0666", SYMLINK+="iAHRS6 iahrs6"
KERNEL=="ttyUSB*", KERNELS=="1-2.2.4.1", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", MODE="0666", SYMLINK+="iAHRS7 iahrs7"

# Logitech F710 receiver, XInput mode (switch on X): read with libusb, no kernel driver.
SUBSYSTEM=="usb", ATTR{idVendor}=="046d", ATTR{idProduct}=="c21f", MODE="0666"

# reSpeaker XVF3800 4-Mic Array: fixed ALSA card id, open as hw:respeaker / plughw:respeaker.
ACTION=="add", SUBSYSTEM=="sound", KERNEL=="card*", ATTRS{idVendor}=="2886", ATTRS{idProduct}=="001a", ATTR{id}="respeaker"

# Orbbec Gemini 335Lg (2bc5:080b): Orbbec SDK (libusb), UVC and IMU (hidraw) access. Needs a USB 3 data cable
# (on a USB 2 cable it enumerates at 480M). The SDK / ROS driver finds the camera by serial number, not by /dev path.
SUBSYSTEM=="usb", ATTR{idVendor}=="2bc5", MODE="0666", GROUP="video"
SUBSYSTEM=="hidraw", ATTRS{idVendor}=="2bc5", MODE="0666"
SUBSYSTEM=="video4linux", ATTRS{idVendor}=="2bc5", MODE="0666", GROUP="video"
SUBSYSTEM=="video4linux", ATTRS{idVendor}=="2bc5", ATTRS{idProduct}=="080b", ENV{ID_USB_INTERFACE_NUM}=="00", ATTR{index}=="0", SYMLINK+="gemini0_depth"
SUBSYSTEM=="video4linux", ATTRS{idVendor}=="2bc5", ATTRS{idProduct}=="080b", ENV{ID_USB_INTERFACE_NUM}=="04", ATTR{index}=="0", SYMLINK+="gemini0_color"

# ESP32-S3 safety board (DevKitC UART USB port; the firmware builds with ARDUINO_USB_CDC_ON_BOOT=0). The bridge is a
# CP2102N (10c4:ea60, the same IDs as the iAHRS, ttyUSB*) or a CH343 (1a86:55d3, ttyACM*) depending on the board
# revision, so match its serial number (udevadm info -a -n /dev/ttyUSBx | grep serial) and uncomment one line:
# KERNEL=="ttyUSB*", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", ATTRS{serial}=="<serial>", MODE="0666", SYMLINK+="esp32_safety"
# KERNEL=="ttyACM*", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="55d3", ATTRS{serial}=="<serial>", MODE="0666", SYMLINK+="esp32_safety"
EOF

sudo udevadm control --reload-rules
sudo udevadm trigger
sleep 1

for dev in /dev/Unitree /dev/CANable /dev/Xsens /dev/esp32_safety /dev/iAHRS{0..7}; do
    if [[ -e "$dev" ]]; then
        sudo chmod 777 "$dev"
    fi
done

# USB CANable2 is SLCAN over CDC ACM. Onboard mttcan already occupies can0,
# so the adapter is brought up as can1.
if [[ -e /dev/CANable ]] && command -v slcand >/dev/null 2>&1; then
    sudo modprobe slcan 2>/dev/null || true
    if ! ip link show can1 >/dev/null 2>&1; then
        sudo slcand -o -c -s8 /dev/CANable can1
        sleep 0.5
    fi
    sudo ip link set can1 up
fi

# Unitree L2 lidar on eno1: the lidar is 192.168.1.62 and sends UDP 6101 -> 192.168.1.2:6201, so the host takes
# 192.168.1.2/24 (no default route: internet stays on Wi-Fi).
if ip link show eno1 >/dev/null 2>&1 && command -v nmcli >/dev/null 2>&1; then
    if ! nmcli -t -f NAME con show | grep -qx unitree-lidar; then
        sudo nmcli con add type ethernet ifname eno1 con-name unitree-lidar ipv4.method manual \
            ipv4.addresses 192.168.1.2/24 ipv4.never-default yes ipv6.method disabled \
            connection.autoconnect yes connection.autoconnect-priority 10
    fi
    sudo nmcli con up unitree-lidar >/dev/null 2>&1 || true   # no carrier yet: autoconnect brings it up later
fi
