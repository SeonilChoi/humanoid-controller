# Humanoid Controller

This project controls a humanoid robot.
It can talk to motors, sensors, and a joystick.

## Supported hardware

### Motors

| Status             | Hardware    |
| ------------------ | ----------- |
| :heavy_check_mark: | `Unitree`   |
| :heavy_check_mark: | `Cubemars`  |

### Sensors

| Status             | Hardware    |
| ------------------ | ----------- |
| :heavy_check_mark: | `Xsens MTi` |
| :heavy_check_mark: | `iAHRS` |

### Joysticks

| Status             | Hardware   |
| ------------------ | ---------- |
| :heavy_check_mark: | `DualSense` |
| :heavy_check_mark: | `Logitech F710` (switch on X, MODE LED off) |

## Layout

| Path | What |
|---|---|
| `hardware/motor`, `hardware/imu`, `hardware/joy` | hardware libraries: motor bus (Unitree, CubeMars), IMUs (Xsens MTi, iAHRS), pad (Logitech F710, DualSense); headers and sources side by side (a generation branch adds its boards here, e.g. `hardware/safety`) |
| `policy/` | ONNX policy runner (`onnx_policy`) and the shared robot interfaces (`robot.hpp`, `robot_io.hpp`, `kinematics.hpp`, `controller.hpp`) |
| `ros2/` | ROS 2 part: the hardware nodes, the ROS `robot_io`, the I3 arbiter, the pad layout, the topic names |
| `<robot>/` | one robot's code in one folder: robot class, nodes, launch file, tests, `robot.cmake`, README (generation branches only, e.g. `arti_h1/`) |
| `config/hardware/` | example yaml per driver; `config/<robot>/` holds a robot's configs (generation branches only) |
| `tools/` | bench programs, one `.cpp` each: `motor_check`, `imu_check`, `joy_check`, `comm_timeout` |
| `tests/` | shared host-only tests (`ctest`); `tests/check.hpp` is the check helper every test uses |
| `third_party/xspublic` | vendored Xsens SDK, built by CMake with its own Makefiles |
| `launch/`, `msg/`, `srv/` | launch file of the hardware nodes, package-local interfaces |

One `CMakeLists.txt` builds everything. Every include is written from the package root
(`#include "hardware/motor/motor_manager.hpp"`, `"policy/robot.hpp"`, `"ros2/topics.hpp"`). The top-level
`CMakeLists.txt` names no robot: it builds every `tools/*.cpp`, generates every `msg/*.msg` and `srv/*.srv`, and
includes every `<robot>/robot.cmake`, so main merges into a generation branch without touching the same lines.

## Clone
```bash
cd ~/
git clone https://github.com/SeonilChoi/humanoid_controller.git
```

## Setup

1. Install the required packages.
```bash
cd ~/humanoid_controller
sudo apt update
xargs -a ./requirements/apt-packages.txt sudo apt install -y
```

2. Install Pinocchio. The robot uses it to read the URDF.
```bash
cd ~/
sudo apt install -y cmake build-essential git \
  libeigen3-dev libboost-all-dev \
  liburdfdom-dev liburdfdom-headers-dev \
  python3-dev python3-numpy
git clone --recursive https://github.com/stack-of-tasks/pinocchio
cd ~/pinocchio && mkdir build && cd build
cmake .. \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX=$HOME/.local \
  -DBUILD_PYTHON_INTERFACE=OFF \
  -DBUILD_TESTING=OFF
make -j2
make install
```

3. Install ONNX Runtime. The robot controller needs it.
On Jetson, use the ARM64 package.
```bash
mkdir -p ~/.local
cd /tmp
wget https://github.com/microsoft/onnxruntime/releases/download/v1.20.1/onnxruntime-linux-aarch64-1.20.1.tgz
tar -xzf onnxruntime-linux-aarch64-1.20.1.tgz
cp -r onnxruntime-linux-aarch64-1.20.1/include/. ~/.local/include/
cp -r onnxruntime-linux-aarch64-1.20.1/lib/. ~/.local/lib/
```

4. Set these environment variables. Add them to `~/.bashrc` if you want them in every new terminal.
```bash
export CMAKE_PREFIX_PATH=$HOME/.local:$CMAKE_PREFIX_PATH
export LD_LIBRARY_PATH=$HOME/.local/lib:$LD_LIBRARY_PATH
export PKG_CONFIG_PATH=$HOME/.local/lib/pkgconfig:$PKG_CONFIG_PATH
```

5. Install the udev rules so USB devices have the right names and permissions.
This script uses `sudo`. After it finishes, unplug and plug in your USB devices again.
If the devices are already plugged in, the script also sets permissions and brings up USB CANable as `can1`.
```bash
cd ~/humanoid_controller/requirements
./udev-rules.sh
```

## Build

Build the libraries, the bench tools and the host tests. CMake also builds the Xsens library
(`third_party/xspublic`).

Make sure the environment variables from Setup are still set.
```bash
cd ~/humanoid_controller
mkdir -p build && cd build
cmake ..
make -j2
```

## Run

After a successful build, you will find these programs in `build/tools/` (in a colcon build:
`build/humanoid_controller/tools/`):

- `motor_check <motor yaml>` — opens every motor in the yaml with zero gains (nothing moves) and prints the positions
- `imu_check <imu yaml>` — prints every IMU in the yaml (Xsens, iAHRS, several at once)
- `leg_imu_log <imu yaml>` — records IMUs that send by themselves (iAHRS sync mode, `type: iahrs_stream`) with rate and dropout statistics; `iahrs_setup` reads / changes / restores an iAHRS's sync settings (asked-for step); `leg_contact_check` finds foot contact in a recorded log; `leg_imu_analyze` gives noise, time lag, vibration peaks, contact and link tilt against a controller log
- `joy_check <joy yaml>` — pad key check (buttons and sticks)
- `comm_timeout` — motor command-timeout test (procedure on the generation branch, `tools/comm_timeout.md`)
- `ctest --output-on-failure` — host-only tests

Run the commands from `build/`. Press `Ctrl+C` to stop.

### Motor test
```bash
cd ~/humanoid_controller/build
./tools/motor_check ../config/hardware/unitree.yaml
./tools/motor_check ../config/hardware/cubemars.yaml
```

### IMU test
```bash
cd ~/humanoid_controller/build
./tools/imu_check ../config/hardware/xsens_mti.yaml
./tools/imu_check ../config/hardware/iahrs.yaml       # two iAHRS
```

iAHRS IMUs (`type: iahrs`, USB serial, ASCII protocol of
[iahrs_driver_ros2](https://github.com/SeonilChoi/iahrs_driver_ros2)): several IMUs go in one yaml's `sensors:` list.
Every entry gets its own index and its own thread; a sensor that fails stops alone.
The iAHRS output uses the Xsens units and axes (quaternion w x y z, rad/s, m/s^2 with gravity, deg C).
One iAHRS update polls `q`, `g`, `a` (and `t` every 100th update) and takes about 11 ms at 115200 baud,
so use `period: 10000` or more. The driver reopens the port after an unplug.
The CP2102 adapters of the iAHRS all report serial `0001`, so the udev rules name them by USB port
(the port of each `/dev/iAHRS<n>` is listed in `requirements/udev-rules.sh`). Keep each IMU on its port, or edit `KERNELS` in
`requirements/udev-rules.sh` (`udevadm info -q property -n /dev/ttyUSBx | grep ID_PATH`).

### Joystick test

For a DualSense, first check the joystick driver.
```bash
udevadm info -a /dev/input/js0 | grep -E 'DRIVER'
```

You will see `hid-generic` or `hid-playstation`.
Then set `axis_layout` in `config/hardware/dualsense.yaml`
(and in the robot's pad yaml on its generation branch):

- `hid-generic` → `generic`
- `hid-playstation` → `playstation`

```yaml
type: dualsense
device: /dev/input/js0
period: 4000
axis_layout: generic
```

```bash
cd ~/humanoid_controller/build
./tools/joy_check ../config/hardware/dualsense.yaml
./tools/joy_check ../config/hardware/f710.yaml
```

### Robot
Robot code (`<robot>/`: class, nodes, launch file, tests, README) and its configs (`config/<robot>/`) are on the
generation branches: `arti-h1`, `arti-h2`, `arti-h3`. Check out the branch for your robot.

## ROS 2

The repository is also the ROS 2 package `humanoid_controller` (ament_cmake). Each hardware role is a node, written
as a component, so a launch file loads them all into one container with intra-process communication:

| Node (plugin) | Library | Topics / services |
|---|---|---|
| `motor_bus` (`humanoid_controller::MotorBusNode`) | `hardware/motor` | sub `motor_bus/commands` (MotorCommands), pub `motor_bus/states` (MotorStates, 500 Hz), srv `motor_bus/get_info`, `motor_bus/set_homing_offset`, `motor_bus/stop` |
| `imu` (`humanoid_controller::ImuNode`) | `hardware/imu` | pub `imu/imu_<index>/data` (sensor_msgs/Imu), `imu/imu_<index>/temperature` (500 Hz), srv `imu/no_rotation_update` |
| `joy` (`humanoid_controller::JoyNode`) | `hardware/joy` | pub `joy/state` (sensor_msgs/Joy, 100 Hz, only while the pad is connected; layout in `ros2/joy_layout.hpp`) |

Each node reads the same hardware yaml as the bench tools (parameter `config_file`). The messages in `msg/` and
`srv/` are package-local: they carry hardware data inside the robot only. A robot class reaches the hardware through
`policy/robot_io.hpp`; the ROS 2 version of that interface (`ros2/ros_robot_io.cpp`) reads these topics, so
the control code is the same with and without ROS 2. Controller nodes, robot launch files and robot parameters are
on the generation branches (`<robot>/`).

Build in a colcon workspace (ROS 2 sourced, Setup steps 1-4 done). The build was last checked on ROS 2 Humble
(Ubuntu 22.04, aarch64).
```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
ln -s ~/humanoid_controller .
cd ~/ros2_ws
colcon build --packages-select humanoid_controller --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```
On a computer with 8 GB of memory the default parallel build runs out of memory (`c++: fatal error: Killed signal`):
the files that use Pinocchio need about 2 GB each. Build with two jobs, one package at a time:
```bash
MAKEFLAGS="-j2" colcon build --executor sequential --packages-select humanoid_controller --cmake-args -DCMAKE_BUILD_TYPE=Release
```
Our own libraries are static on purpose (the top-level `CMakeLists.txt` says why): a component library must not need
a `lib*.so` of ours that is not installed.
The Xsens libraries are built with `-fPIC` in `third_party/xspublic` so they can go into the shared component
libraries.

Hardware nodes only, paths relative to the directory you start from:
```bash
cd ~/humanoid_controller/build
ros2 launch humanoid_controller hardware.launch.py robot_config:=../config/<robot>/<robot yaml>
```

The plain cmake build above works without ROS 2; it builds the libraries, the bench tools and the host tests.

## Troubleshooting

### Joystick axes look swapped

Ubuntu and Jetson often use different joystick drivers.
Check the driver and set `axis_layout` as shown in the Run section.

### Jetson Orin Nano: `slcand` is missing

On a Jetson Orin Nano, `slcand` is not installed by default.
You need to build two extra kernel modules.

The steps below use L4T R36.4.4 kernel sources.

Download kernel sources:
```bash
mkdir -p ~/kernel-src && cd ~/kernel-src
wget https://developer.nvidia.com/downloads/embedded/l4t/r36_release_v4.4/sources/public_sources.tbz2
tar -xf public_sources.tbz2
cd Linux_for_Tegra/source
tar -xf kernel_src.tbz2
```

Build the modules:
```bash
mkdir -p ~/can-mods/slcan ~/can-mods/gs_usb

cp ~/kernel-src/Linux_for_Tegra/source/kernel/kernel-jammy-src/drivers/net/can/slcan.c \
   ~/can-mods/slcan/
echo 'obj-m := slcan.o' > ~/can-mods/slcan/Makefile

cp ~/kernel-src/Linux_for_Tegra/source/kernel/kernel-jammy-src/drivers/net/can/usb/gs_usb.c \
   ~/can-mods/gs_usb/
echo 'obj-m := gs_usb.o' > ~/can-mods/gs_usb/Makefile

make -C /lib/modules/$(uname -r)/build M=$HOME/can-mods/slcan modules
make -C /lib/modules/$(uname -r)/build M=$HOME/can-mods/gs_usb modules
```

Check that the module matches your kernel (`uname -r`).
On Jetson Orin Nano it often looks like `5.15.148-tegra SMP preempt`.
```bash
modinfo ~/can-mods/slcan/slcan.ko | grep vermagic
modinfo ~/can-mods/gs_usb/gs_usb.ko | grep vermagic
```

Install the modules:
```bash
sudo mkdir -p /lib/modules/$(uname -r)/kernel/drivers/net/can/usb
sudo cp ~/can-mods/slcan/slcan.ko  /lib/modules/$(uname -r)/kernel/drivers/net/can/
sudo cp ~/can-mods/gs_usb/gs_usb.ko /lib/modules/$(uname -r)/kernel/drivers/net/can/usb/
sudo depmod -a

sudo modprobe slcan
sudo modprobe gs_usb
lsmod | grep -E 'slcan|gs_usb'

echo -e 'slcan\ngs_usb' | sudo tee /etc/modules-load.d/can-extra.conf
```

Bring up the CAN interface.
Use the same name as in your motor config. For example, a robot motor config may use `can1`.
After the udev rules, the CANable adapter may appear as `/dev/CANable`.
```bash
sudo slcand -o -c -s8 /dev/CANable can1
sudo ip link set can1 up
```