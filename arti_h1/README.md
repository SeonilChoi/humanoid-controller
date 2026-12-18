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

## Run

Branch `arti-h1` runs the Olaf method (arXiv 2512.16705; training project
[ARTI-H1-Olaf](https://github.com/SeonilChoi/ARTI-H1-Olaf)) with separate walking and standing policies, on ROS 2
only. The robot class runs as the component `humanoid_controller::ArtiH1ControllerNode` (`arti_h1_controller`) next
to the hardware nodes and the ESP32 safety link node (`humanoid_controller::SafetyLinkNode`, `safety_link`), all in
one container (`arti_h1/arti_h1.launch.py`, parameters `config/arti_h1/ros2.yaml`, robot yaml
`config/arti_h1/robot_olaf.yaml`). The control loop runs in the node's own thread (steady clock,
`policy.control_dt`, 50 Hz); the ESP32 heartbeat counter advances only from that loop. `humanoid_interfaces`
(humanoid-interfaces/ros2/humanoid_interfaces) must be in the same colcon workspace.

```bash
cd ~/ros2_ws && colcon build --packages-up-to humanoid_controller --cmake-args -DCMAKE_BUILD_TYPE=Release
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
motor goes limp** (kp 0, damping only; no policy). **Support the robot**, put it on the jig so that every joint sits at
its zero (URDF zero), and keep it still. Every 0.5 s it prints, per joint, the ~2 s average reading (should be 0 on the
jig), the motor id, its homing_offset now -> suggested (offset - reading), and right - left per joint pair. Copy the
suggestions into motor.yaml once the numbers are steady, then home again and re-check (the readings should be near
0). Ctrl+C stops.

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
the next touchdown).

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
