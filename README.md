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

### Joysticks

| Status             | Hardware   |
| ------------------ | ---------- |
| :heavy_check_mark: | `DualSense` |
| :heavy_check_mark: | `Logitech F710` (switch on X, MODE LED off) |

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

Build the project. CMake also builds the Xsens library.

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
- `build/examples/example_f710 ../config/robot/ARTI-H1/joy_f710.yaml` — test the Logitech F710 key mapping
- `build/examples/example_hiproll_static` — hip roll static compliance test on the jig (`tools/hiproll_static/README.md`; `--dry-run` without hardware)
- `build/ARTI-H1` — run the robot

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
To use an iAHRS as the robot's body IMU, set the `imu_body` index in `config/robot/ARTI-H1/sensor.yaml` to an
`iahrs` entry (the iAHRS has no gyro bias command; `--imu-calib` still averages the bias in the controller).

### Joystick test

First, check the joystick driver.
```bash
udevadm info -a /dev/input/js0 | grep -E 'DRIVER'
```

You will see `hid-generic` or `hid-playstation`.
Then set `axis_layout` in `config/hardware/joy/dualsense.yaml`
(and in `config/robot/ARTI-H1/joy.yaml` if you run the robot):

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
```

### Robot
```bash
cd ~/humanoid_controller/build
./ARTI-H1 ../config/robot/ARTI-H1/robot.yaml                 # AMP policy (robot.yaml model_file)
./ARTI-H1 ../config/robot/ARTI-H1/robot.yaml --ppo           # RL-only PPO policy (robot.yaml ppo_model_file)
./ARTI-H1 ../config/robot/ARTI-H1/robot.yaml --model ../config/robot/ARTI-H1/agent_s2r_340000.onnx   # any other ONNX
./ARTI-H1 ../config/robot/ARTI-H1/robot_velocity.yaml        # velocity-command policy (r21, new pelvis / -20-40-20 zero, 81-D obs)
./ARTI-H1 ../config/robot/ARTI-H1/robot_velocity.yaml --imu-calib     # force the IMU stabilisation (gyro bias + attitude convergence)
./ARTI-H1 ../config/robot/ARTI-H1/robot_velocity.yaml --no-imu-calib  # skip it (default: policy.imu_still_time in the yaml)
```
**On a fault** (11-13): the program no longer damps the joints and exits on an IMU stop (no new MTi samples for
`policy.imu_stale_time`), a motor link fault (a Unitree motor missing 5 replies in a row, or a serial write / timeout
error) or, with `policy.joy_loss_hold: true`, a lost joystick. Instead the policy stops, every joint holds its last target with the policy kp / kd and moves
to the default stance over `policy.fault_settle_time` (1 s; 0 = freeze where it was), and the controller keeps running
and logging. By default (`joy_loss_hold: false`) a lost joystick is only logged: the policy keeps running on the zero
command (stands) and walks again once the pad reconnects. The terminal prints `[ArtiH1] t=... s FAULT: ...` (and `cleared: ...` if it comes back; the hold stays,
restart to walk again); the CSV column `fault` has the bits 1 IMU, 2 motor link, 4 joystick, 8 holding. What to do:
support the robot, read the FAULT line, then `Ctrl+C` (the log is flushed) and fix the cause before restarting. A fall
(tilt > `policy.max_tilt`) still damps the joints and exits, and a link fault during homing still aborts homing.

**Home-offset check on the jig** (`--no-torque`, replaces the old right-leg-only `--limp-right`):
`./ARTI-H1 ../config/robot/ARTI-H1/robot_olaf.yaml --no-torque` (any robot yaml). The robot homes as usual (keep it in
the air), then **every leg motor goes limp** (kp 0, damping only; no policy). **Support the robot**, put it on the jig
so that every joint sits at its zero (URDF zero), and keep it still. Every 0.5 s it prints, per joint, the ~2 s average
reading (should be 0 on the jig), the motor id, its homing_offset now -> suggested (offset - reading), and right - left
per joint pair. Copy the suggestions into motor.yaml once the numbers are steady, then home again and re-check (the
readings should be near 0). Ctrl+C stops.

**IMU test without motors** (`--no-homing`): the motor ports and the joystick are never opened (no homing, no torque,
no policy). Every IMU in the robot yaml `sensors` list is logged at `policy.control_dt` to `<log_file>_imu_<stamp>.csv`
and printed at 5 Hz (roll / pitch / yaw, gyro, |acc|, temperature); an IMU rotating faster than 30 deg/s is marked
`<== MOVING`, so turning one sensor by hand shows its name and index. `robot_olaf_exp.yaml` is `robot_olaf.yaml` with
the Xsens plus two iAHRS IMUs (`sensor_exp.yaml`, /dev/iAHRS0 and /dev/iAHRS1; the policy still uses only `imu_body`):
`./ARTI-H1 ../config/robot/ARTI-H1/robot_olaf_exp.yaml --no-imu-calib --no-torque --no-homing`

**Branch `arti-h1`** (was `arti-h1-olaf`): the Olaf method (arXiv 2512.16705; training project
[ARTI-H1-Olaf](https://github.com/SeonilChoi/ARTI-H1-Olaf)) on the KB robot, with separate walking and standing
policies:

```bash
./ARTI-H1 ../config/robot/ARTI-H1/robot_olaf.yaml            # starts STAND; pad cross = WALK, circle = STAND
./ARTI-H1 ../config/robot/ARTI-H1/robot_olaf.yaml --observe  # check the state estimate / observation (no policy)
```

`policy.observation: olaf` loads two ONNX models: `model_file` (walking, 80-D obs) and `olaf.stand_model_file`
(standing, 79-D). Both observe the pelvis pose and velocity relative to a *path frame*, so the controller runs:

* a state estimate (`ArtiH1::olaf_estimate`): the paper's contact-aided invariant EKF (Hartley et al. [42],
  `robot/robots/olaf_inekf.hpp`). It propagates on the MTi-3 gyro and accelerometer and corrects with the leg
  kinematics of each sole in contact (contact = within 12 mm of the lowest sole). It starts from the MTi-3 attitude on
  the first 3 control steps. Its pelvis orientation, position and velocity go into the observation.
* the path frame and the clock (`olaf_advance`). WALK integrates the stick path velocity. STAND converges to the
  feet midpoint with τ 0.5 s. Either way the frame is kept within 0.10 m / 0.35 rad of the pelvis.

* the runtime chain of the paper (Sec. VII-C). The policy runs at 50 Hz (`policy.control_dt: 0.02`). A 600 Hz servo
  thread ramps linearly from the previous q_des to the new one over the control period (first-order hold), applies
  the 5.24 rad/s slew limit and a 37.5 Hz first-order low-pass, and writes the motor commands. The Unitree bus
  (8 ms master period) samples that signal at 125 Hz.

The training env builds the actor observation with the same filter (`olaf/inekf.py`; the C++ and torch versions
agree to 1e-14 on the same input), and simulates the same runtime chain with 600 Hz physics, so the policy is
trained on both. Motor
temperatures are observed, clipped to [70, 85] °C (below 70 °C they all read −1).

Stick mapping:

| Mode | Control |
|---|---|
| WALK | Left stick: vx / vy. Right stick left/right: turn. Ranges vx −0.12..0.15 m/s, vy ±0.068 m/s, wz ±0.4 rad/s, projected onto the reference clips as in training |
| STAND | Left stick: trunk pitch / roll. Right stick: trunk yaw / height (dz −3..+1.5 cm) |

The CSV adds the columns `olaf_walk`, `est_*`, `path_*`, `contact_l/r` and `g0..g3`. The ONNX files come from
`scripts/export_onnx.py` in the training project (`agent_olaf_walk.onnx`, `agent_olaf_stand.onnx`,
`olaf_walk_keys.yaml`).

`--ppo` / `--model` combine with `--blind-imu` and `--observe`. With `--ppo` / `--model` the log file name includes
the model name, so AMP and PPO runs stay apart.

**Tag `archive/arti-h1-new-pelvis`** (11-12, was a branch): new pelvis (hip_yaw mount 317.07 mm, was 280.65) and leg joint zero
-20/40/-20 deg instead of -45/90/-45 (q_new = q_old + hip_pitch 25, knee -50, ankle_pitch -25 deg). `motor.yaml`
homing offsets / limits, `robot.urdf`, the default pose and the IMU offset (z 0.34667) follow the new zero. Re-home
after switching to this branch; the models trained on the old zero (r05-r16, `robot.yaml` AMP / PPO models) do not
match this `motor.yaml`. The old-pelvis setup was on branch `arti-h1-s2r-600k` (r16; branch deleted, its commits remain in the repo history).

`robot_velocity.yaml` runs `agent_vel_r21_240000.onnx` with `policy.observation: velocity_history`: the 81-D
`ArtiH1VelocityEnv` observation (pelvis gyro, gravity in the pelvis frame, joint pos - default pose, joint vel, the last
three actions, last joint target - default pose, raw command) instead of the 116-D AMP one, and
`policy.target_rate_limit: 5.24` (rad/s): each control step the joint target moves at most 5.24 * control_dt from the
previous one, as in training. `policy.target_lowpass_alpha: 0.6` low-passes the target before that limit
(target = previous + 0.6 * (q_des - previous)); without it the r12 policy chattered at 30 Hz on the robot; r14-r21 were trained with this low-pass in the loop; r15+ are also trained against per-joint homing errors (r21: up to 0.20 rad on ankle_pitch). Full stick = vx 0.15 m/s, vy 0.08 m/s, yaw 0.4 rad/s; a released stick (zero command)
stands still. The previous 45-D model still works with `model_file: .../agent_vel_r05_240000.onnx`,
`observation: velocity` and no `target_rate_limit`. `--observe` prints the velocity observation in both modes. Do not
use `--model` with a velocity ONNX on `robot.yaml` (the AMP layout would be fed to it; the ONNX input size check stops
it).

### ARTI-H1 on ROS 2

The same robot class runs as the component `humanoid_controller::ArtiH1ControllerNode` (`arti_h1_controller`) next to
the hardware nodes and the ESP32 safety link node (`humanoid_controller::SafetyLinkNode`, `safety_link`), all in one
container (`launch/arti_h1.launch.py`, parameters `config/robot/ARTI-H1/ros2.yaml`). The control loop is the plain
executable's main loop in the node's own thread (steady clock, `policy.control_dt`, olaf 50 Hz); the ESP32 heartbeat
counter advances only from that loop. `humanoid_interfaces` (humanoid-interfaces/ros2/humanoid_interfaces) must be in
the same colcon workspace.

```bash
cd ~/ros2_ws && colcon build --packages-up-to humanoid_controller --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
cd ~/humanoid_controller/build      # relative paths in the yaml files resolve from here, as before
ros2 launch humanoid_controller arti_h1.launch.py                                       # robot_olaf.yaml
ros2 launch humanoid_controller arti_h1.launch.py observe:=true                         # --observe
ros2 launch humanoid_controller arti_h1.launch.py safety_link:=../config/robot/ARTI-H1/safety_link.yaml
ros2 launch humanoid_controller arti_h1.launch.py imu_test_only:=true                   # --no-homing
```

| Plain flag | Launch argument / parameter (`arti_h1_controller`) |
|---|---|
| `<config_file>` | `robot_config:=...` / `robot_config_file` |
| `--model F` | `model_file:=F` |
| `--ppo` | `use_ppo_model:=true` |
| `--observe` / `--no-torque` | `observe:=true` / `no_torque:=true` |
| `--blind-imu` | `blind_imu:=true` |
| `--imu-calib` / `--no-imu-calib` | `imu_calibration:=on` / `off` (default `yaml`) |
| `--no-homing` | `imu_test_only:=true` |
| `--safety-link F` | `safety_link:=F` (default: robot yaml `safety_link_config_file`; `none` = off) |
| (fixed 10 s) | `start_delay` |
| - | `i3:=true` (`i3.enable`): autonomous mode, see below |

I3 (`humanoid_interfaces` 1.0): the controller subscribes `/humanoid/joy_command` and `/humanoid/gateway_heartbeat`
and publishes `/humanoid/robot_status` (every control tick), `/humanoid/policy_switched` and
`/humanoid/robot_heartbeat` (10 Hz). It starts in joystick mode and gateway commands do nothing. With `i3:=true`,
START on the pad while standing with the sticks released switches to autonomous mode: accepted commands (fresh
gateway heartbeat, request WALK / STAND / NONE, `valid_for` > 0) then replace the sticks and cross / circle. Any pad
input, a lost pad, a fault hold or an emergency stop returns to joystick mode at once (a walking robot then stands at
the next touchdown). The plain `ARTI-H1` executable is still built and behaves as before.

## ROS 2 (Jazzy)

The repository is also the ROS 2 package `humanoid_controller` (ament_cmake). Each hardware role is a node, written
as a component, so a launch file loads them all into one container with intra-process communication:

| Node (plugin) | Library | Topics / services |
|---|---|---|
| `motor_bus` (`humanoid_controller::MotorBusNode`) | `hardware/motor` | sub `motor_bus/commands` (MotorCommands), pub `motor_bus/states` (MotorStates, 500 Hz), srv `motor_bus/get_info`, `motor_bus/set_homing_offset`, `motor_bus/stop` |
| `imu` (`humanoid_controller::ImuNode`) | `hardware/sensor` | pub `imu/imu_<index>/data` (sensor_msgs/Imu), `imu/imu_<index>/temperature` (500 Hz), srv `imu/no_rotation_update` |
| `joy` (`humanoid_controller::JoyNode`) | `hardware/joy` | pub `joy/state` (sensor_msgs/Joy, 100 Hz, only while the pad is connected; layout in `ros2/include/humanoid_controller/joy_layout.hpp`) |

Each node reads the same hardware yaml as the plain programs (parameter `config_file`). The messages in `msg/` and
`srv/` are package-local: they carry hardware data inside the robot only. A robot class reaches the hardware through
`robot/core/robot_io.hpp`; the ROS 2 version of that interface (`ros2/src/ros_robot_io.cpp`) reads these topics, so
the control code is the same with and without ROS 2. Controller nodes, robot launch files and robot parameters are
on the generation branches.

Build in a colcon workspace (ROS 2 Jazzy sourced, Setup steps 1-4 done):
```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
ln -s ~/humanoid_controller .
cd ~/ros2_ws
colcon build --packages-select humanoid_controller --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```
If `lib/xspublic` was built before (plain build), run `make clean` there once: the Xsens libraries are now built
with `-fPIC` so they can go into the shared component libraries.

Hardware nodes only, paths relative to the directory you start from:
```bash
cd ~/humanoid_controller/build
ros2 launch humanoid_controller hardware.launch.py robot_config:=../config/robot/<robot>/robot.yaml
```

The plain cmake build above still works without ROS 2; it builds the libraries and the examples only.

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
Use the same name as in your motor config. For example, `config/robot/ARTI-H1/motor.yaml` uses `can1`.
After the udev rules, the CANable adapter may appear as `/dev/CANable`.
```bash
sudo slcand -o -c -s8 /dev/CANable can1
sudo ip link set can1 up
```