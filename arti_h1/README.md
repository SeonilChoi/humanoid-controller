# ARTI-H1

ARTI-H1 code of `humanoid_controller` (branch `arti-h1`). The shared parts (hardware libraries, policy runner and
robot interfaces, hardware nodes, bench tools) are described in the top-level `README.md`.

| Path | What |
|---|---|
| `arti_h1/arti_h1.hpp` | the robot class `robot::ArtiH1` |
| `arti_h1/olaf_math.hpp` | pure Olaf numerics: observation vector, path frame / clock step, walk command projection, servo chain (host-tested) |
| `arti_h1/olaf_inekf.hpp` | contact-aided invariant EKF |
| `arti_h1/*.cpp` | `arti_h1.cpp` construction, `observation.cpp` attitude / estimate / observation, `mode.cpp` WALK / STAND switching, I3 mode, stops, control step, `servo.cpp` action post-processing (servo thread), `safety.cpp` ESP32 safety link, `homing.cpp` start-up and limp check, `logging.cpp` CSV logs and printouts |
| `arti_h1/test_olaf_parity.cpp`, `arti_h1/gen_olaf_parity_fixture.py` | Olaf parity test against the training env (below) |
| `arti_h1/arti_h1_controller_node.cpp`, `arti_h1/safety_link_node.cpp`, `arti_h1/ros_safety_io.*`, `arti_h1/arti_h1.launch.py` | controller node, safety-link node, ROS `SafetyIO`, launch file |
| `arti_h1/robot.cmake` | everything ARTI-H1 builds: safety link, robot class, tests, nodes, launch install (included by the top-level `CMakeLists.txt`) |
| `hardware/safety/` | ESP32 safety link, host side (frame codec from humanoid-interfaces `safety_frame/`), with its tests (`test_safety_*.cpp`) |
| `msg/SafetyHostState.msg` | safety-link host state (SafetyStatus is in humanoid_interfaces) |
| `config/arti_h1/` | `robot_olaf.yaml` (robot yaml), `motor.yaml`, `sensor.yaml`, `joy_f710.yaml` (pad in use), `joy_dualsense.yaml` (fallback pad), `safety_link.yaml`, `ros2.yaml`, `robot.urdf`, the two ONNX policies, `olaf_walk_keys.yaml`, `sysid.yaml` and `sysid_motion_292.yaml` (sysid tests) |
| `tools/sysid.cpp`, `tools/comm_timeout.md` | ARTI-H1 joint system identification; the command-timeout procedure for the shared `tools/comm_timeout.cpp` |
| `tools/jetson_check.sh`, `tools/policy_bench.cpp`, `tools/loop_jitter.cpp`, `tools/imu_rate.cpp`, `tools/i3_link_check.py`, `tools/timing_stats.hpp` | on-board computer experiments (below) |
| `config/arti_h1/zenoh_bridge.json5`, `requirements/systemd/`, `requirements/install-services.sh` | Zenoh-ROS 2 bridge config; start-up services |

## Run

Branch `arti-h1` runs the Olaf method (arXiv 2512.16705; training project
[ARTI-H1-Olaf](https://github.com/SeonilChoi/ARTI-H1-Olaf)) with separate walking and standing policies, on ROS 2
only. The robot class runs as the component `humanoid_controller::ArtiH1ControllerNode` (`arti_h1_controller`) next
to the hardware nodes and the ESP32 safety link node (`humanoid_controller::SafetyLinkNode`, `safety_link`), all in
one container (`arti_h1/arti_h1.launch.py`, parameters `config/arti_h1/ros2.yaml`, robot yaml
`config/arti_h1/robot_olaf.yaml`). The control loop runs in the node's own thread (steady clock,
`policy.control_dt`, 50 Hz); the ESP32 heartbeat counter advances only from that loop. `humanoid_interfaces`
must be in the same colcon workspace: link the whole humanoid-interfaces checkout (branch `arti-h1`) into `src/`,
colcon finds the package in `ros2/humanoid_interfaces`.

The Jetson runs ROS 2 Humble (Ubuntu 22.04) and has 8 GB of memory, so build with two jobs, one package at a time
(the default parallel build is killed for lack of memory):
```bash
ln -s ~/humanoid-interfaces ~/ros2_ws/src/humanoid-interfaces      # once
cd ~/ros2_ws && MAKEFLAGS="-j2" colcon build --executor sequential --packages-up-to humanoid_controller --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
cd ~/humanoid_controller/build      # relative paths in the yaml files resolve from here
ros2 launch humanoid_controller arti_h1.launch.py              # starts STAND; pad cross = WALK, circle = STAND
ros2 launch humanoid_controller arti_h1.launch.py observe:=true                # state estimate / observation, no policy
ros2 launch humanoid_controller arti_h1.launch.py safety_link:=../config/arti_h1/safety_link.yaml
ros2 launch humanoid_controller arti_h1.launch.py imu_test_only:=true          # IMU test, no motors
```

| Launch argument | Parameter (`arti_h1_controller`) | Meaning |
|---|---|---|
| `robot_config:=F` | `robot_config_file` | robot yaml (default `robot_olaf.yaml`) |
| `model_file:=F` | `model_file` | walking ONNX instead of the yaml `model_file` (the log file name gets the model name) |
| `observe:=true` | `observe` | home, hold the default pose, print the observation at 5 Hz |
| `no_torque:=true` | `no_torque` | home-offset check on the jig, below |
| `imu_calibration:=on/off` | `imu_calibration` | IMU stabilisation forced on / off (default `yaml`: `policy.imu_still_time`) |
| `imu_test_only:=true` | `imu_test_only` | IMU test without motors, below |
| `safety_link:=F` | `use_safety_link`, `safety_link_config_file` | ESP32 safety link (default: the robot yaml `safety_link_config_file`; `none` = off) |
| - | `start_delay` | s between homing and the policy (10) |
| `i3:=true` | `i3.enable` | autonomous mode, below |

**Stops.** Every stop is a protective stop or an emergency stop.

- Protective stop (motor power stays on, the robot stands still, it ends by itself):
  - IMU lost (no new MTi samples for `policy.imu_stale_time`): the policy stops, every joint holds its last target with
    the policy kp / kd and moves to the default stance over `policy.fault_settle_time` (1 s; 0 = freeze where it was).
    Once the IMU is fresh again for `policy.imu_recover_time` (1 s) the STAND policy starts, reset like a policy switch.
  - Joystick lost: the pad reads as released, so the policy stands on the zero command. When the pad is back its input
    counts only after the sticks are inside `policy.stick_deadzone` and cross / circle / START are released.
  - ToF near, ToF fault (autonomous mode), no ToF floor baseline: from the ESP32 (WALK ends at the next touchdown).
- Emergency stop (latched; the power request is cleared, so the ESP32 opens the motor contactor; zero motor commands):
  a fall (tilt > `policy.max_tilt`), a motor link loss (a Unitree motor missing 5 replies in a row, or a serial write /
  timeout error), safety link lost, motor power off. Only the operator re-arm ends it; then restart the controller.
  Without a safety link a fall or a motor link loss damps the joints and ends the launch instead.

The terminal prints `[ArtiH1] t=... s FAULT: ...` and `cleared: ...`; the CSV column `fault` has the bits 1 IMU, 2 motor
link, 4 joystick, 8 IMU hold, 16 emergency stop, 32 ToF protective stop. A link fault during homing still aborts
homing.

**Home-offset check on the jig** (`no_torque:=true`): the robot homes as usual (keep it in the air), then **every leg
motor goes limp** (kp 0, damping only; no policy). **Support the robot**, put it on the jig and keep it still. The jig
holds the -20/40/-20 deg pose, and the joint zero is the -45/90/-45 deg pose of the training model, so on the jig
hip_pitch / knee / ankle_pitch read **-25 / +50 / +25 deg** and the other joints 0 (`policy.jig_pose` in the robot
yaml). Every 0.5 s it prints, per joint, the ~2 s average reading, the jig value, the error (reading - jig, should be
0), the motor id, its homing_offset now -> suggested (offset - error), and right - left per joint pair. Copy the
suggestions into motor.yaml once the numbers are steady, then home again and re-check (the errors should be near 0).
Ctrl+C stops.

**Joint zero and the policy files**: the ONNX files output joint targets (`q_des`), so they carry the default pose and
the joint limits of the model they were exported from. Never run a policy exported for another joint zero: check
`policy.default_pose` against the export before the first run, and start on the hanger.

**IMU test without motors** (`imu_test_only:=true`): only the imu node and the controller run (no motor bus, pad or
safety link). Every IMU in the robot yaml `sensors` list is logged at `policy.control_dt` to
`<log_file>_imu_<stamp>.csv` and printed at 5 Hz (roll / pitch / yaw, gyro, |acc|, temperature); an IMU rotating faster
than 30 deg/s is marked `<== MOVING`, so turning one sensor by hand shows its name and index.

**Olaf controller.** `policy.observation: olaf` (the only observation this controller supports) loads two ONNX models:
`model_file` (walking, 80-D obs) and `olaf.stand_model_file` (standing, 79-D). Both observe the pelvis pose and
velocity relative to a *path frame*, so the controller runs:

* a state estimate (`ArtiH1::olaf_estimate`, `arti_h1/observation.cpp`): the paper's contact-aided invariant EKF (Hartley et al. [42],
  `arti_h1/olaf_inekf.hpp`). It propagates on the MTi-3 gyro and accelerometer and corrects with the leg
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
trained on both. Motor temperatures are observed, clipped to [70, 85] °C (below 70 °C they all read −1).

Stick mapping:

| Mode | Control |
|---|---|
| WALK | Left stick: vx / vy. Right stick left/right: turn. Ranges vx −0.12..0.15 m/s, vy ±0.068 m/s, wz ±0.4 rad/s, projected onto the reference clips as in training |
| STAND | Left stick: trunk pitch / roll. Right stick: trunk yaw / height (dz −3..+1.5 cm) |

The CSV adds the columns `olaf_walk`, `est_*`, `path_*`, `contact_l/r` and `g0..g3`. The ONNX files come from
`scripts/export_onnx.py` in the training project (`agent_olaf_walk.onnx`, `agent_olaf_stand.onnx`,
`olaf_walk_keys.yaml`). Only the two models `robot_olaf.yaml` names are kept in `config/arti_h1/`.

I3 (`humanoid_interfaces` 1.0): the controller subscribes `/humanoid/joy_command` and `/humanoid/gateway_heartbeat`
and publishes `/humanoid/robot_status` (every control tick), `/humanoid/policy_switched` and
`/humanoid/robot_heartbeat` (10 Hz). It starts in joystick mode and gateway commands do nothing. With `i3:=true`,
START on the pad while standing with the sticks released switches to autonomous mode: accepted commands (fresh
gateway heartbeat, request WALK / STAND / NONE, `valid_for` > 0) then replace the sticks and cross / circle. Any pad
input, a lost pad, an IMU hold or an emergency stop returns to joystick mode at once (a walking robot then stands at
the next touchdown). Commands and gateway heartbeats older than `i3.max_message_age` (0.5 s, by their send time)
are dropped, so the clocks of the operator PC and this computer must agree (NTP / chrony); the node warns when it
drops one.

## On-board computer experiments

What can be checked with the on-board computer (Jetson) alone, before the new body is assembled. Run the commands
from `build/` (a colcon build: `build/humanoid_controller/`), in this order. Each program prints `PASS` or `FAIL` on its
last line and exits with 0 (pass), 1 (fail) or 2 (error).

**These move nothing.** None of them sends a motor command; J1-J5, J8, J9 open no motor at all.

| # | Experiment | Parts | Command | Pass |
|---|---|---|---|---|
| J1 | Environment, devices | Jetson, USB parts | `../tools/jetson_check.sh` | `0 failed` |
| J2 | Build, host tests | Jetson | `colcon build` (two jobs), `ctest` | build ends, all tests pass |
| J3 | Policy inference time | Jetson | `./tools/policy_bench` | slowest update < control period |
| J4 | Control-loop timing | Jetson | `./tools/loop_jitter` | 0 missed periods, 0 stalls |
| J5 | Same, while speaking | Jetson | `loop_jitter` + `speech_bench.py --loop` | as J4 |
| J6 | Body IMU | Xsens | `./tools/imu_check`, `./tools/imu_rate` | axes right; longest gap < limit |
| J7 | Pad | F710 | `./tools/joy_check` | sticks, directions, buttons right |
| J8 | Microphone | ReSpeaker | `../tools/jetson_check.sh --mic` | recording is not silent |
| J9 | Link to the operator PC | operator PC | `python3 ../tools/i3_link_check.py` | heartbeats arrive, none lost |
| J10 | Start-up services | Jetson, sudo | `../requirements/install-services.sh` | after a reboot the units are active |

Speech synthesis time and memory are measured in humanoid-behavior (`tools/speech_bench.py`, its README).

**All at once, unattended.** `tools/jetson_run.sh` pulls, builds into `build/_jetson`, runs J1-J4 (and J6 when the
body IMU is plugged in), and pushes the text output as its own branch `jetson-results-<time>`. It moves nothing, uses
no sudo and records no sound or picture. `--no-push` keeps the results in `build/jetson_results/`; `--iahrs-read` also
reads (does not change) the sync settings of the leg IMUs that are plugged in. The plain CMake build needs the
`humanoid-interfaces` checkout (branch `arti-h1`) next to this repository. **It builds without ROS 2**
(`-DHUMANOID_CONTROLLER_ROS2=OFF`), so the ROS 2 nodes are not compiled by it: check those with the colcon build of
J2 and one start with `imu_test_only:=true` (opens no motor bus, pad or safety link).
```bash
./tools/jetson_run.sh
```

**J1 environment and devices.** Reads only (no sudo). One line per item: `OK`, `FAIL`, `WARN` or `SKIP` (part not
plugged in). Plug in what you have, then:
```bash
../tools/jetson_check.sh --out jetson_check.txt
../tools/jetson_check.sh --lidar-ip <LiDAR address>      # adds a ping to the LiDAR
```
Expected: kernel and L4T, CPU governor and power mode, the Setup packages (yaml-cpp, Eigen, libusb, Pinocchio, ONNX
Runtime, ROS 2), the `slcan` / `gs_usb` modules, the CAN interface of `motor.yaml`, `/dev/Unitree`, `/dev/CANable`,
`/dev/Xsens`, `/dev/esp32_safety`, the pad receiver, the depth camera and the microphone on USB. Pass: `0 failed`
(a `SKIP` is a part that is not connected).

**J2 build and host tests.**
```bash
cd ~/ros2_ws && MAKEFLAGS="-j2" colcon build --executor sequential --packages-up-to humanoid_controller --cmake-args -DCMAKE_BUILD_TYPE=Release
cd build/humanoid_controller && ctest --output-on-failure
python3 ~/humanoid_controller/tests/test_i3_link_check.py
```
Pass: the build ends without error and every test passes (`timing_stats`, `safety_frame`, `safety_logic`,
`i3_arbiter`, the Olaf parity tests when their fixtures are there).

**J3 policy inference time.** Loads the walking and the standing model of the robot yaml through the controller's
own `OnnxPolicy` and times 5000 updates on random observations.
```bash
./tools/policy_bench ../config/arti_h1/robot_olaf.yaml --out policy_bench.csv
```
```
model   obs   load_ms   mean_ms    p50_ms    p99_ms    max_ms  result
walk     80      ...       ...       ...       ...       ...   PASS
stand    79      ...       ...       ...       ...       ...   PASS
```
Pass: `max_ms` of both models is under the control period (`policy.control_dt`, 20 ms). Write down `p99_ms`.

**J4 control-loop timing.** Runs the 50 Hz control loop (one walking-policy update per tick) and the 600 Hz servo
loop the way the controller schedules them, with no hardware, for 60 s. Set the CPU governor to `performance` first
(J1 prints it): with `schedutil` the servo loop was late by up to 4.6 ms and missed periods while other work ran;
with `performance` its worst lateness was 0.35 ms. The setting is lost at a reboot.
```bash
echo performance | sudo tee /sys/devices/system/cpu/cpu*/cpufreq/scaling_governor
```
```bash
tegrastats --interval 1000 --logfile tegrastats_idle.log &     # temperature and power next to it
./tools/loop_jitter ../config/arti_h1/robot_olaf.yaml ../config/arti_h1/safety_link.yaml --out loop_idle.csv
kill %1
```
```
loop       ticks period_ms late_mean  late_p99  late_max   gap_max  missed  stalls
control     3000    20.000       ...       ...       ...       ...       0       0
servo      36000     1.667       ...       ...       ...       ...     ...       0
```
`late_*` is how late a tick started (ms), `gap_max` the longest time between two ticks, `missed` the ticks that started
a whole period late, `stalls` the gaps over `loop_timeout_ms` of `safety_link.yaml` (60 ms: beyond it the ESP32
heartbeat counter stops and the motor contactor opens). Pass: the control row has `missed 0` and `stalls 0`. The
servo row is for the record.

**J5 the same while the speaker program synthesises.** In a second terminal start the load, then repeat J4:
```bash
~/humanoid-behavior/.venv/bin/python ~/humanoid-behavior/tools/speech_bench.py --repeat 1 --loop 90   # terminal 2
./tools/loop_jitter ../config/arti_h1/robot_olaf.yaml ../config/arti_h1/safety_link.yaml --out loop_speech.csv
```
Pass: as J4. If it fails, lower the speaker program's thread count and repeat (`speech_bench.py --threads 1,2,4`
shows what each count costs).

**J6 body IMU.** `imu_check` for the axes and signs by eye (tilt and turn the sensor), `imu_rate` for dropouts:
```bash
./tools/imu_check ../config/arti_h1/sensor.yaml
./tools/imu_rate ../config/arti_h1/sensor.yaml ../config/arti_h1/robot_olaf.yaml --seconds 60
```
```
imu     samples   rate_hz  gap_p99_ms  gap_max_ms     tail_ms  result
0           ...       ...         ...         ...         ...  PASS
```
`imu_rate` counts a new sample whenever the reading changes (polled at 1 kHz). Pass: the longest time without a new
sample (`gap_max_ms`, `tail_ms`) is under `policy.imu_stale_time` (0.2 s, the controller's "IMU lost" limit).

**J7 pad.** `./tools/joy_check ../config/arti_h1/joy_f710.yaml` (top-level README, Joystick test).

**J8 microphone.** Records 5 s (speak or clap) into `./mic_check_<time>.wav`:
```bash
arecord -l                                   # find the card number of the microphone
../tools/jetson_check.sh --mic plughw:<card>,0
```
Pass: `OK recording ... peak N / 32767` (a silent file fails).

**J9 link to the operator PC.** `tools/i3_link_check.py` stands where the controller stands on I3, without the
controller: it publishes a robot heartbeat and a status that says joystick mode and emergency stop, and counts the
gateway's heartbeats. It opens no hardware and executes no command; it refuses to start when the controller is running.
The bridge is `zenoh-bridge-ros2dds` (not in this repository; install it first) with
`config/arti_h1/zenoh_bridge.json5`: loopback only, I3 topics only, no multicast scouting.
```bash
# Jetson, terminal 1: the bridge
zenoh-bridge-ros2dds -c ../config/arti_h1/zenoh_bridge.json5
# Jetson, terminal 2: tunnel to the gateway PC (the gateway keeps connect: tcp/127.0.0.1:7447)
ssh -N -R 127.0.0.1:7447:127.0.0.1:7447 <user>@<gateway PC>
# operator PC: start the gateway with robot.kind: zenoh (humanoid-llm-gateway README)
# Jetson, terminal 3
source ~/ros2_ws/install/setup.bash
python3 ../tools/i3_link_check.py --seconds 30
```
```
gateway heartbeat: 300 received (10.0 Hz), 0 lost, 0 with another major, longest pause ... ms, age median ... ms
PASS: heartbeats with major 1, none lost, no pause over 300 ms
```
Pass: that line, and on the operator PC `get_status` shows joystick mode and emergency stop; a `walk` request ends
`rejected` and appears here as nothing or as a line ending `not executed`. The age is the network delay only when the
two clocks are synchronised.

**J10 start-up services.** `requirements/install-services.sh` uses sudo: run it yourself. It installs
`humanoid-can` (the CAN interface up, no frame sent), `humanoid-zenoh-bridge` and `humanoid-speech`. **The controller
is not started at boot**: it homes the legs when it starts, so an operator starts it by hand with the robot on the
hanger.
```bash
../requirements/install-services.sh          # --remove undoes it
sudo reboot
systemctl status humanoid-can humanoid-zenoh-bridge humanoid-speech
ip link show can1
```
Pass: after the reboot the installed units are `active` and `can1` is `UP`, with nobody logged in.

**These need motor power** (already there; run them only when asked to):

| Program | Moves | Before it starts |
|---|---|---|
| `motor_check` | no (zero gains) | - |
| `comm_timeout` | **yes**, one joint | asks for a typed `yes` (`--dry-run` does not) |
| `sysid` | **yes**, all 12 joints | asks for a typed `yes`, then Enter per test |
| `arti_h1.launch.py` | **yes**, homing at start | robot on the hanger |

These talk to the motors directly, so the stop that always works is motor power: with the contactor open (emergency
stop) no motor can move, whatever these programs send.

**Waiting for parts:** safety link and re-arm (ESP32, contactor, e-stop buttons), front ToF protective stop (ToF,
ESP32), speaker loudness (speaker), depth camera and LiDAR data (their SDKs are not installed yet), the full
controller (new body).

**Sensor pre-tests** (LiDAR, depth camera, localization) are in the `humanoid-perception` repository, branch
`arti-h1`: `docs/arti_h1_pretests.md` for the order and commands, `docs/external.md` for the drivers to get. Do J1-J4
first. Its test 4 (all sensors on) repeats J4 (`loop_jitter`) while the sensors run. The sensors only read: they do not
change what the robot does.

## Leg IMU experiments

Two iAHRS IMUs sit on the legs, one on each foot (index 0 left, 1 right). The robot has no contact sensors, so these
experiments look at whether the foot IMUs can tell contact, slip and vibration. **Recording and
offline checks only: nothing here is read by the controller, the control path or the policy input.** The body IMU
entry in `config/arti_h1/sensor.yaml`, the request / response iAHRS driver (`type: iahrs`) and `imu_test_only` are
unchanged.

**Sync mode.** The request / response driver gets about 85 samples a second and no time stamp, too slow for an
impact. The IMU can also send by itself ("sync data": one line every period, with its own time). `type: iahrs_stream`
(`hardware/imu/iahrs_stream.hpp`) only listens to that; it never writes to the IMU. One IMU runs one of the two modes.

**Changing an IMU's settings** (sync output on, period, data mask, baud rate) is done with `tools/iahrs_setup`. The
IMU keeps these settings after power-off, so this is an asked-for step, one IMU at a time:

```bash
./tools/iahrs_setup read    /dev/iAHRS0 --baud 115200 --record records/iahrs0_before.txt   # reads only; keep this file
./tools/iahrs_setup apply   /dev/iAHRS0 --baud 115200 --record records/iahrs0_before.txt \
                            --period-ms 5 --data 0x8D --new-baud 921600                    # lists the commands, asks for "yes"
./tools/iahrs_setup restore /dev/iAHRS0 --baud 921600 --record records/iahrs0_before.txt   # back to the recorded values
```

`0x8D` = time, acceleration, angular velocity, quaternion. The commands are from the vendor manual and were tried
only against a made-up IMU: run `read` first and check that its output makes sense before any `apply`.
`/dev/iAHRS0` must be the left foot's USB port and `/dev/iAHRS1` the right foot's: set the rules in
`requirements/udev-rules.sh` again whenever the IMUs move to other ports.

**Without the robot** (IMUs on the bench, motor power off):

| # | Experiment | Command | Record |
|---|---|---|---|
| L1 | Both found and read | `ls -l /dev/iAHRS*`, then `iahrs_setup read` on each | device name per port, settings |
| L2 | Sync output rate and dropouts | `leg_imu_log` at 10, 5 and 2 ms periods | rate, interval p50 / p99, lost, clock |
| L3 | Control-loop timing with both on | `leg_imu_log` next to `loop_jitter` (J4) | `loop_jitter` result, CPU |
| L4 | Time offset to the body IMU | both on one board, shake it, `leg_imu_log` with a yaml holding both, then `leg_imu_analyze lag` | lag between the two |
| L5 | Still noise, 30 min | `leg_imu_log --seconds 1800 --out`, then `leg_imu_analyze noise` | mean, spread and drift per axis |
| L6 | Tap test | tap the foot IMU's mount, `leg_imu_log --out`, then `leg_contact_check` | peak size, over-range, impacts found |

```bash
./tools/leg_imu_log ../config/hardware/iahrs_legs.yaml --min-rate 180 --max-gap 0.05 --seconds 60 --out records/legs.csv
./tools/leg_contact_check records/legs.csv --index 0 --limits ../config/arti_h1/foot_contact.yaml --out records/contact_left.csv
```

- `leg_imu_log` prints per IMU the rate, the interval between the IMU's own time stamps, the longest gap, the samples
  lost by that time, and the IMU clock's speed against the computer's (`clock`, 1 = same); last line `PASS` / `FAIL`
  against `--min-rate` and `--max-gap` (set them for the period under test: 180 Hz fits a 5 ms period).
- `leg_contact_check` reads the log, lists contact phases, impacts and slips of one IMU and gives no verdict.
- The limits in `config/arti_h1/foot_contact.yaml` are first values. Set `still_*` from L5 and `impact_accel` from L6.
- `leg_imu_analyze` works on the recorded CSV and gives numbers, no verdict:

```bash
./tools/leg_imu_analyze noise    records/legs.csv                          # L5: mean, spread, drift per axis
./tools/leg_imu_analyze lag      records/legs.csv --a 2 --b 0              # L4: how much later index 0 is than index 2
./tools/leg_imu_analyze spectrum records/legs.csv --index 0 --max-hz 80    # R3: largest vibration peaks
./tools/leg_imu_analyze contact  records/legs.csv --index 0 --limits ../config/arti_h1/foot_contact.yaml \
                                 --log <controller log>.csv --side left    # R1, R4
```

- `leg_imu_analyze tilt` (link tilt against an encoder angle) stays in the tool for an IMU fixed to a link for a
  one-off zero-offset check; the robot carries no link IMU.

- For L4 the body IMU goes into a copy of the leg yaml as one more entry (its own index, 2 above); the controller
  must not run then, because one program holds the body IMU's port.

**With the hung robot** (needs the robot; these are the controller's normal hung tests with the leg IMUs recorded
next to them, so the rules of those tests apply):

| # | Experiment | Compare with | Looks for |
|---|---|---|---|
| R1 | Foot contact from the foot IMU while stepping | gait clock, motor currents (controller log) | contact phases match the gait |
| R3 | Foot vibration while standing and stepping | step frequency | resonances, loose mounts |
| R4 | Slip | foot IMU rate during contact | slips found, false alarms |

Run `leg_imu_log --out` in a second terminal for the whole controller run, then `leg_imu_analyze` on its CSV and
the controller's log (`log_file` of the robot yaml):

- **Lining up the two records.** The controller log counts time from its own start; `leg_imu_analyze` finds the
  offset by matching how much the leg moves in both (IMU turning rate against joint speeds) and prints it with a
  match score. Start recording before the robot moves and include clear starts and stops; give `--offset` when the
  match is weak.
- **R1 / R4** `contact`: share of time in contact by the foot IMU and by the controller's own estimate (`contact_l`,
  `contact_r`), how often the two agree, touchdown time differences, slip samples, and the leg's joint torques in
  contact against swing.
- **R3** `spectrum`: the largest peaks of a foot IMU's acceleration, standing and stepping.

These programs were tried on made-up records only; the first real records decide what they still need.

**Later, not here:** a body-velocity estimate from contact, body IMU and joint angles, and that velocity as a policy
input, are candidates for the next generation. The simulation needs the same sensor model first.

## Hardware notes

- To use an iAHRS as the robot's body IMU, set the `imu_body` index in `config/arti_h1/sensor.yaml` to an
  `iahrs` entry (the iAHRS has no gyro bias command; `imu_calibration` still averages the bias in the controller).
- DualSense fallback: set `axis_layout` in `config/arti_h1/joy_dualsense.yaml` as in the top-level README
  (Joystick test) and point `joy_handler_config_file` in `robot_olaf.yaml` at it. F710 key check:
  `./tools/joy_check ../config/arti_h1/joy_f710.yaml`.
- `config/arti_h1/motor.yaml` uses the CAN interface `can1`.
- Hardware nodes only: `ros2 launch humanoid_controller hardware.launch.py robot_config:=../config/arti_h1/robot_olaf.yaml`.

## Olaf parity test

`arti_h1/test_olaf_parity.cpp` feeds the inputs recorded from the training env (humanoid-sim
`ArtiH1OlafEnv`) through `arti_h1/olaf_math.hpp`, the code the controller runs, and compares with what the env
produced: the actor observation (80 / 79), the path frame / clock / standing g step, the servo chain (first-order
hold, slew limit, low-pass) tick by tick, the walk command projection, the low-pass alpha and slew per tick.
The fixtures are recorded on the Isaac machine with `arti_h1/gen_olaf_parity_fixture.py` (usage in its header) into
`arti_h1/fixtures/olaf_parity_walk.txt` and `olaf_parity_stand.txt`; ctest runs the test once per fixture. Without a
fixture the test is built but not registered. Not covered: the InEKF itself (already checked against
`olaf/inekf.py`), the leg kinematics and the ONNX runtime.
