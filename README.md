# Humanoid Controller

This project controls a humanoid robot.
It can talk to motors, sensors, and a joystick.

## Supported hardware

### Motors

| Status             | Hardware    |
| ------------------ | ----------- |
| :heavy_check_mark: | `Unitree`   |
| :heavy_check_mark: | `Cubemars`  |
| :heavy_check_mark: | `Dynamixel` |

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
| `hardware/` | shared hardware libraries: `motor`, `sensor`, `joy` (and the boards a generation branch adds) |
| `robot/include/robot/core`, `robot/include/robot/controllers` | shared robot core (`Robot`, `robot_io`, kinematics) and the ONNX policy runner (`onnx_policy`) |
| `robot/robots/<robot>/` | one robot's code, tests and README (generation branches only) |
| `ros2/` | ROS 2 part: `ros2.cmake`, the hardware nodes, the ROS `robot_io`, the I3 arbiter; `ros2/<robot>/` holds a robot's nodes, cmake and launch files (generation branches only) |
| `config/hardware/` | example yaml per driver; `config/robot/<robot>/` holds a robot's configs (generation branches only) |
| `examples/` | small driver demos |
| `tools/<name>/` | bench tools: program, CMakeLists.txt, README and analysis scripts together |
| `tests/` | shared host-only tests (`ctest`); `tests/check.hpp` is the check helper every test uses |
| `third_party/xspublic` | vendored Xsens SDK, built by CMake with its own Makefiles |
| `launch/`, `msg/`, `srv/` | launch file of the hardware nodes, package-local interfaces |

No shared cmake file names a robot: `hardware/`, `robot/robots/`, `tools/` and `ros2/` pick up the directories a
generation branch adds, so main merges into a generation branch without touching the same lines.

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

Build the libraries, the examples, the bench tools and the host tests. CMake also builds the Xsens library
(`third_party/xspublic`).

Make sure the environment variables from Setup are still set.
```bash
cd ~/humanoid_controller
mkdir -p build && cd build
cmake ..
make -j2
```

## Run

After a successful build, you will find these programs:

- `build/examples/example_unitree` — test Unitree motors
- `build/examples/example_cubemars` — test Cubemars motors
- `build/examples/example_dynamixel` — test Dynamixel motors
- `build/examples/example_xsens` — test the Xsens IMU
- `build/examples/example_imu` — test every IMU in a sensor config (Xsens, iAHRS, several at once)
- `build/examples/example_dualsense` — test the joystick
- `build/examples/example_f710` — test the Logitech F710 key mapping
- `build/tools/<name>/<name>` — bench tools (`tools/<name>/`), e.g. `build/tools/comm_timeout/comm_timeout`
- `ctest --output-on-failure` — host-only tests

Run the commands from `build/`. Press `Ctrl+C` to stop.

### Motor test
The last number is the goal position in radians.
```bash
cd ~/humanoid_controller/build
./examples/example_unitree ../config/hardware/motor/unitree.yaml 0.0
./examples/example_cubemars ../config/hardware/motor/cubemars.yaml 0.0
./examples/example_dynamixel ../config/hardware/motor/dynamixel.yaml 0.0
```

### Sensor test
```bash
cd ~/humanoid_controller/build
./examples/example_xsens ../config/hardware/sensor/xsens_mti.yaml
```

iAHRS IMUs (`type: iahrs`, USB serial, ASCII protocol of
[iahrs_driver_ros2](https://github.com/SeonilChoi/iahrs_driver_ros2)) and several IMUs at once:
```bash
./examples/example_imu ../config/hardware/sensor/iahrs.yaml       # two iAHRS
./examples/example_imu ../config/hardware/sensor/multi_imu.yaml   # Xsens + two iAHRS
```
Every entry in `sensors:` gets its own index and its own thread; a sensor that fails stops alone.
The iAHRS output uses the Xsens units and axes (quaternion w x y z, rad/s, m/s^2 with gravity, deg C).
One iAHRS update polls `q`, `g`, `a` (and `t` every 100th update) and takes about 11 ms at 115200 baud,
so use `period: 10000` or more. The driver reopens the port after an unplug.
The CP2102 adapters of the iAHRS all report serial `0001`, so the udev rules name them by USB port
(`/dev/iAHRS0` = port 1-1.2, `/dev/iAHRS1` = port 1-1.3, `/dev/iAHRS2` = port 1-1.1, `/dev/iAHRS3` = port 1-1.4). Keep each IMU on its port, or edit `KERNELS` in
`requirements/udev-rules.sh` (`udevadm info -q property -n /dev/ttyUSBx | grep ID_PATH`).

### Joystick test

First, check the joystick driver.
```bash
udevadm info -a /dev/input/js0 | grep -E 'DRIVER'
```

You will see `hid-generic` or `hid-playstation`.
Then set `axis_layout` in `config/hardware/joy/dualsense.yaml`
(and in the robot's `joy.yaml` on its generation branch):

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
./examples/example_dualsense ../config/hardware/joy/dualsense.yaml
./examples/example_f710 ../config/hardware/joy/f710.yaml
```

### Robot
Robot code (`robot/robots/<robot>/`, with its own README), its nodes and launch files (`ros2/<robot>/`) and its
configs (`config/robot/<robot>/`) are on the generation branches: `arti-h1`, `arti-h2`, `arti-h3`. Check out the
branch for your robot.

## ROS 2 (Jazzy)

The repository is also the ROS 2 package `humanoid_controller` (ament_cmake). Each hardware role is a node, written
as a component, so a launch file loads them all into one container with intra-process communication:

| Node (plugin) | Library | Topics / services |
|---|---|---|
| `motor_bus` (`humanoid_controller::MotorBusNode`) | `hardware/motor` | sub `motor_bus/commands` (MotorCommands), pub `motor_bus/states` (MotorStates, 500 Hz), srv `motor_bus/get_info`, `motor_bus/set_homing_offset`, `motor_bus/stop` |
| `imu` (`humanoid_controller::ImuNode`) | `hardware/sensor` | pub `imu/imu_<index>/data` (sensor_msgs/Imu), `imu/imu_<index>/temperature` (500 Hz), srv `imu/no_rotation_update` |
| `joy` (`humanoid_controller::JoyNode`) | `hardware/joy` | pub `joy/state` (sensor_msgs/Joy, 100 Hz, only while the pad is connected; layout in `ros2/include/humanoid_controller/joy_layout.hpp`) |

Each node reads the same hardware yaml as the examples (parameter `config_file`). The messages in `msg/` and
`srv/` are package-local: they carry hardware data inside the robot only. A robot class reaches the hardware through
`robot/core/robot_io.hpp`; the ROS 2 version of that interface (`ros2/src/ros_robot_io.cpp`) reads these topics, so
the control code is the same with and without ROS 2. Controller nodes, robot launch files and robot parameters are
on the generation branches (`ros2/<robot>/`).

Build in a colcon workspace (ROS 2 Jazzy sourced, Setup steps 1-4 done):
```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
ln -s ~/humanoid_controller .
cd ~/ros2_ws
colcon build --packages-select humanoid_controller --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```
The Xsens libraries are built with `-fPIC` in `third_party/xspublic` so they can go into the shared component
libraries. A tree that built them before in `hardware/sensor/lib/xspublic` (the old place) can delete that directory.

Hardware nodes only, paths relative to the directory you start from:
```bash
cd ~/humanoid_controller/build
ros2 launch humanoid_controller hardware.launch.py robot_config:=../config/robot/<robot>/<robot yaml>
```

The plain cmake build above works without ROS 2; it builds the libraries, the examples, the bench tools and the host
tests.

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