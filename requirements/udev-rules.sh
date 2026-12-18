#!/usr/bin/env bash
set -euo pipefail

cat << 'EOF' | sudo tee /etc/udev/rules.d/99-humanoid-controller.rules
ACTION=="add", KERNEL=="ttyACM*", SUBSYSTEM=="tty", ATTRS{idVendor}=="16d0", ATTRS{idProduct}=="117e", ATTRS{serial}=="2061317B5230", MODE="0666", SYMLINK+="CANable"
KERNEL=="ttyUSB*", ATTRS{idVendor}=="0403", ATTRS{idProduct}=="6014", ATTRS{serial}=="FTBW2W11", MODE="0666", SYMLINK+="Unitree"
KERNEL=="ttyUSB*", ATTRS{idVendor}=="0403", ATTRS{idProduct}=="6014", ATTRS{serial}=="FTBENY4L", MODE="0666", SYMLINK+="Dynamixel"
KERNEL=="ttyUSB*", ATTRS{idVendor}=="2639", MODE="0666", SYMLINK+="Xsens"
# iAHRS IMUs (CP2102, all with serial 0001): named by USB port, so keep each IMU on its port.
KERNEL=="ttyUSB*", KERNELS=="1-1.2", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", MODE="0666", SYMLINK+="iAHRS0"
KERNEL=="ttyUSB*", KERNELS=="1-1.3", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", MODE="0666", SYMLINK+="iAHRS1"
KERNEL=="ttyUSB*", KERNELS=="1-1.1", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", MODE="0666", SYMLINK+="iAHRS2"
KERNEL=="ttyUSB*", KERNELS=="1-1.4", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", MODE="0666", SYMLINK+="iAHRS3"
ACTION=="add", SUBSYSTEM=="usb-serial", ATTR{latency_timer}="1"
# Logitech F710 receiver, XInput mode (switch on X): read with libusb, no kernel driver.
SUBSYSTEM=="usb", ATTR{idVendor}=="046d", ATTR{idProduct}=="c21f", MODE="0666"
# ESP32-S3 safety board (DevKitC UART USB port; the firmware builds with ARDUINO_USB_CDC_ON_BOOT=0). The bridge is a
# CP2102N (10c4:ea60, the same IDs as the iAHRS, ttyUSB*) or a CH343 (1a86:55d3, ttyACM*) depending on the board
# revision, so match its serial number (udevadm info -a -n /dev/ttyUSBx | grep serial) and uncomment one line:
# KERNEL=="ttyUSB*", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", ATTRS{serial}=="<serial>", MODE="0666", SYMLINK+="esp32_safety"
# KERNEL=="ttyACM*", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="55d3", ATTRS{serial}=="<serial>", MODE="0666", SYMLINK+="esp32_safety"
EOF

sudo udevadm control --reload-rules
sudo udevadm trigger
sleep 1

for dev in /dev/Unitree /dev/Dynamixel /dev/CANable /dev/Xsens /dev/esp32_safety /dev/iAHRS0 /dev/iAHRS1 /dev/iAHRS2 /dev/iAHRS3; do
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
