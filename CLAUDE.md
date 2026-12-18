# humanoid_controller, branch `arti-h1`: working notes for Claude

This repository runs the Olaf-style (arXiv 2512.16705) **walking and standing policies** on the real ARTI-H1 robot.
The policies are trained in `/opt/isaac/projects/humanoid_sim` (successor of `arti_h1_olaf`). Read that project's
`CLAUDE.md` for the training history, real2sim and the evaluation criteria. This file covers the controller side.

## 1. Principles

- **The controller must reproduce the training env exactly.** Every observation term, reset, filter and clock here
  mirrors `ArtiH1OlafEnv` (`humanoid_sim/.../tasks/direct/olaf/olaf_env.py`, `olaf_env_cfg.py`). Any change on one side
  needs the same change on the other, in the same piece of work. Most robot failures so far came from a mismatch
  (switch reset, servo start, estimator bias), not from the policy.
- **Change the controller only to match training, or for safety.** Do not tune behaviour here that the policy was not
  trained with (for example a different low-pass for walking: 20 Hz made the sim walk fall 33x more).
- **Every deployment is reversible.** Keep the previous ONNX in `config/robot/ARTI-H1/` and write the fallback in the
  yaml comment.

## 2. Repository and working rules

- **Checkout:** `/opt/isaac/projects/humanoid_controller_olaf` is a standalone clone of SeonilChoi/humanoid_controller on
  branch `arti-h1` (was `arti-h1-olaf` until 2026-12-18). The repo keeps only `main` (shared code), `arti-h1`,
  `arti-h2` and `arti-h3`; the old experiment branches are gone, and two with unmerged work are kept as tags
  `archive/arti-h1-new-pelvis` and `archive/arti-d1-new-2830k`. Prefer a temporary WIP commit over `git stash`.
- **Credentials:** the shell has none. The user pushes, or gives a token in a message; use it only in that push command
  (`https://x-access-token:<token>@github.com/SeonilChoi/humanoid_controller.git arti-h1:arti-h1`) and never
  store it. Commit and push only when asked. The user also commits robot logs to this branch from the robot PC, so
  `git fetch` before committing and expect fast-forward conflicts.
- **Build:** only on the robot PC (Jetson Orin, `~/humanoid_controller_olaf`): `mkdir -p build && cd build && cmake .. && make -j2`.
  This dev PC has no yaml-cpp / onnxruntime / system Eigen, so the full build cannot be checked here. For a header-only
  change (for example `olaf_inekf.hpp`), compile a small test program against it with a local Eigen copy, and say
  clearly that the full build was not checked.
- **Real logs:** `arti_h1_olaf_run_<YYYYMMDD_HHMMSS>.csv`, written on the robot. Logs are not kept in git: on 12-18
  every run log up to 12-02 (olaf, velocity and hip roll runs) and sysid_logs.zip were removed from the history and
  archived on the dev PC under `humanoid-ws-logs/` (`humanoid-controller-arti-h1-logs-all-history.zip`, same paths inside). Commit ids in
  older notes that point at log commits are from before that rewrite.

## 3. Running

```bash
cd ~/humanoid_controller_olaf/build
./ARTI-H1 ../config/robot/ARTI-H1/robot_olaf.yaml             # starts STAND; pad cross = WALK, circle = STAND
./ARTI-H1 ../config/robot/ARTI-H1/robot_olaf.yaml --observe   # estimator / observation check, no policy
```
Other flags: `--imu-calib` / `--no-imu-calib` (default `policy.imu_still_time: 10` s of gyro bias and attitude
convergence), `--blind-imu`, `--model <onnx>`, `--no-torque` (home, then both legs limp: put the robot on the
jig at the joint zero and read the suggested `homing_offset` per motor; README), `--no-homing` (IMU test only: motor
ports and joystick are never opened; every IMU in the yaml `sensors` is logged to `<log_file>_imu_<stamp>.csv` and
printed, the rotating one is marked; `robot_olaf_exp.yaml` = robot_olaf.yaml + two iAHRS IMUs (iAHRS0 / iAHRS1), not used by the policy).
Ctrl+C stops and flushes the log.

ROS 2 (Jazzy, same robot class and loop; README "ARTI-H1 on ROS 2"): build with colcon on the robot PC
(`colcon build --packages-up-to humanoid_controller`, humanoid_interfaces in the same workspace), then from `build/`:
`ros2 launch humanoid_controller arti_h1.launch.py [observe:=true] [safety_link:=../config/robot/ARTI-H1/safety_link.yaml]`.
The flags above are launch arguments / parameters (`config/robot/ARTI-H1/ros2.yaml`). The control tick stays a steady
timer in the controller node's own thread, never a subscription callback; keep it that way. Host tests:
`colcon test --packages-select humanoid_controller` or `ctest` in a plain build.
Hip roll static compliance test on the jig (12-02): `./examples/example_hiproll_static ../config/robot/ARTI-H1/motor.yaml
../config/sysid/hiproll_static.yaml ./hiproll_logs --leg L|R [--dry-run --fast]`, analysis
`tools/hiproll_static/analyze_hiproll_static.py <run_dir>`; procedure and outputs in `tools/hiproll_static/README.md`.

Sticks: WALK left stick = path vx / vy, right stick left / right = turn (vx −0.12..0.15 m/s, vy ±0.068 m/s,
wz ±0.4 rad/s, projected onto the reference keys as in training). STAND left stick = trunk pitch / roll, right stick =
trunk yaw / height (dz −3..+1.5 cm).

Pad (12-02): Logitech F710 (`joy_f710.yaml`, switch on X, **MODE LED off**: on swaps the left stick and the d-pad),
A = cross, B = circle; read with libusb (no xpad on the Jetson), USB permission from `requirements/udev-rules.sh`.
Key check: `./examples/example_f710 ../config/robot/ARTI-H1/joy_f710.yaml`. DualSense fallback: `joy.yaml`.

## 4. Olaf code map

| Part | Code | Training counterpart |
|---|---|---|
| Observation (walk 80-D, stand 79-D) | `ArtiH1::observation()` (`olaf_obs_` branch), layout in `ARTI_H1.hpp` | `ArtiH1OlafEnv._get_observations` |
| State estimate | `ArtiH1::olaf_estimate`, `robot/robots/olaf_inekf.hpp` (`OlafInEKF`) | `ArtiH1OlafEnv._estimate`, `olaf/inekf.py` |
| Path frame, clock, g | `olaf_advance`, `olaf_reset_path`, `olaf_project_walk` | `_pre_physics_step`, `_step_path`, `_walk_blend` |
| Policy switch | cross / circle handling in `observation()`, `olaf_switch_reset` | `_reset_idx` (reset_stand_pose / switch bank) |
| Runtime chain | `olaf_servo_loop` (600 Hz thread): first-order hold → slew 5.24 rad/s → first-order low-pass | `_apply_action` per physics step |
| Faults | `control()`: tilt > `max_tilt` damps and exits; IMU / motor link / (joystick) faults hold the pose | — |

Observation layout (policy joint order): [0:3] pelvis position in the path frame (x, y, height), [3:9] pelvis
orientation relative to the path frame (first two rotation-matrix columns, row-major), [9:12] pelvis-frame linear
velocity, [12:15] gyro, [15:27] joint pos − default, [27:39] joint vel, [39:51] a(t), [51:63] a(t−1), [63:75] motor
temperatures clipped to [70, 85] °C and scaled to [−1, 1], then walk: [75:77] phase cos / sin, [77:80] g = (vx, vy, wz);
stand: [75:79] g = (dz, roll, pitch, yaw). The heading relative to the path is atan2(obs_5, obs_3).

Key behaviour:
- **Estimator:** starts from the MTi-3 attitude over the first 3 control steps. A sole is in contact when it is within
  `contact_tolerance` (12 mm) of the lowest sole. `ekf.freeze_gyro_bias_z: true` holds the gyro z bias at 0 (11-24): a
  free b_g,z absorbed the true yaw rate, so the estimated heading stood still while the robot turned in place at up to
  +13 deg/s.
- **WALK → STAND:** circle requests the switch; WALK keeps stepping with g = 0 and switches at the next touchdown
  (both soles down), at most `stand_switch_timeout` (1 s) later.
- **Switch reset:** on every policy switch a(t) and a(t−1) become clamp((q − default) / `action_scale`), as in the env
  reset. WALK starts at clock phase `walk_start_phase` (0.92).
- **Servo start:** the first q_des is ramped from the standing pose, not jumped to.
- **Per-mode low-pass:** walking 37.5 Hz (= training), standing 20 Hz (`stand_action_lowpass_hz`, an 11-20 robot fix
  for the stand shake).

## 4a. Joystick: policy switching and adjustment (BD-X reference)

The operator interface follows Disney's BD-X robot (Grandia et al., "Design and Control of a Bipedal Robotic
Character", RSS 2024), the predecessor of Olaf: **separate policies per mode, chosen with buttons, and the sticks set
each policy's control input g** instead of joint targets. Keep this structure when changing the pad handling.

- **Mode buttons:** cross = WALK, circle = STAND (rising edge only). The robot starts in STAND. Only one policy runs at
  a time; the other ONNX stays loaded.
- **Sticks are the policy's control input, per mode:**
  - WALK: g = path velocity (vx, vy, wz). Left stick vx / vy, right stick left / right = wz. Full stick = the training
    command range; the command is projected onto the reference coverage (`olaf_project_walk`, the 4-NN blend of the
    walk keys) exactly as the env samples it, so the policy never sees a g it was not trained on.
  - STAND: g = trunk pose (dz, roll, pitch, yaw). Left stick pitch / roll, right stick yaw / height. The stick sets a
    target and g follows it at `stand_command_rate` per second (the env's rate-limited follow), so a stick snap does
    not step the input. Since 11-24 the STAND target is also shaped for the operator (they found it too abrupt):
    continuous deadzone (no step at its edge), expo curve `olaf.stand_stick_expo`, first-order low-pass
    `olaf.stand_target_tau`, and `stand_command_rate` below the training rate. 11-24: expo 0.6 / tau 0.4 s / half rate;
    11-27 (too sluggish): expo 0.4 / tau 0.2 s / 0.75x rate. Everything stays slower than the training follow, so the
    policy sees nothing new. Set expo 0 / tau 0 / training rates for the original feel.
  - `stick_deadzone` 0.1 applies to every axis; a released stick is g = 0 (WALK: step in place, STAND: nominal pose).
- **Transitions as in BD-X:** WALK → STAND is not immediate. Circle sets a request, WALK keeps stepping with g = 0, and
  the switch happens at the next touchdown (both soles in contact), at most `stand_switch_timeout` (1 s) later. In sim
  (`scripts/eval_switch.py`, walk_09 + stand_07) this cut switch falls from 24.6 % (immediate) to 17.6 %. STAND → WALK
  starts the walking clock at `walk_start_phase` 0.92 from the standing pose (the env's reset_stand_pose).
- **Where we differ from BD-X:** BD-X passes the action history through a switch because its actions are smooth. Ours
  are not (the walk policy saturates the knees), and feeding walk's ±1 actions to the stand policy made the robot fall
  on 11-20. So every switch resets a(t), a(t−1) from the measured pose (`olaf_switch_reset`), mirroring `_reset_idx`.
  The path frame is also reset to the pelvis on each switch (`olaf_reset_path`).
- **Tried and removed (11-20):** auto-STAND when the sticks are released in WALK (`walk_stop_hold`) and a
  double-support phase gate. The user chose to keep explicit button switching; do not reintroduce auto-switching
  without asking.
- Any change here must keep the training side consistent: the stand policy trains from walk-policy switch states
  (`switch_bank_file`, `reset_walk_pose_fraction`) and the walk policy from the standing pose at `walk_start_phase`.

## 5. Configuration (`config/robot/ARTI-H1/robot_olaf.yaml`)

| Key | Value | Must match |
|---|---|---|
| `model_file` | `agent_olaf_walk16_240000.onnx` (walk_16, since 11-27, robot test pending: less stomping in sim). Fallbacks: `agent_olaf_walk15_480000.onnx` (walk_15; 11-26 robot: shook and stomped), `agent_olaf_walk_smooth_480000.onnx` (walk_10); walk_13 spun and fell on the robot | — |
| `olaf.stand_model_file` | `agent_olaf_stand_stage6_480000.onnx` (stage 6, since 11-26, robot test pending). Fallback: `agent_olaf_stand_smooth_72000.onnx` (stand_07); stage 4 / 5 shook at 7-9 Hz | — |
| `olaf.walk_keys_file` | `olaf_walk_keys.yaml` | `export_onnx.py --keys_out` (reference clip keys) |
| `policy.control_dt` | 0.02 | decimation 12 at 600 Hz |
| `policy.default_pose` | standing pose (hip_pitch 0.33555, knee −0.67109, ankle_pitch −0.33555) | env init joint_pos |
| `olaf.action_scale` | [0.3 ×4, 0.7, 0.7, 0.8, 0.8, 0.6, 0.6, 0.35, 0.35] | `OLAF_ACTION_SCALE` |
| `olaf.walk_period`, `walk_start_phase` | 0.8 s, 0.92 | reference period, `walk_start_phase` |
| `olaf.path_max_distance`, `path_max_yaw`, `stand_path_tau` | 0.10 m, 0.35 rad, 0.5 s | same names in the cfg |
| `olaf.walk_command_range`, `stand_command_range`, `stand_command_rate` | see yaml | same names in the cfg |
| `olaf.actuator_rate`, `action_lowpass_hz`, `action_rate_limit` | 600 Hz, 37.5 Hz, 5.24 rad/s | sim dt, `action_lowpass_hz`, `action_rate_limit` |
| `olaf.thermal_clip` | [70, 85] | `thermal_clip` |
| `olaf.contact_tolerance`, `olaf.ekf.*` | 0.012 m, noise values, `freeze_gyro_bias_z: true` | `est_contact_tolerance`, `ekf_*`, `ekf_freeze_gyro_bias_z` |
| `foots[].offset`, `sensors[].translation` | sole (−0.026, 0, −0.051), IMU (0.04688, 0, 0.34667) | `ARTI_H1_*_FOOT_OFFSET_FROM_FOOT_LINK`, IMU offset |

Motor homing and joint zero (−20/40/−20 deg) are in `motor.yaml` and are shared with the velocity-policy line; do not
change them for Olaf.

## 6. Deploying new policies

1. In the training project: `python scripts/export_onnx.py --checkpoint <run>/checkpoints/agent_N.pt
   --out <this repo>/config/robot/ARTI-H1/agent_olaf_<walkNN|stand_stageN>_<N>.onnx` (walk: add
   `--keys_out <tmp>.yaml` and diff it against `olaf_walk_keys.yaml`). The script checks ONNX against torch (≤ 1e-6).
   The run directory needs `params/env.yaml`; if the server sent only a checkpoint, copy the params of a stage whose
   export fields (joint names, init pose, action scales, joint limits, observation size) are identical.
2. Point `model_file` / `olaf.stand_model_file` at the new files. The comment states what the policy is, its key sim
   numbers, and the previous file (the fallback).
3. Commit the ONNX files and the yaml together; put the sim evaluation numbers in the commit message.
4. Deploy only policies that pass the criteria in `humanoid_sim/CLAUDE.md` section 4, or say clearly which criterion
   they fail. The sim stand tremor proxy is no longer a gate (stage 5 passed it better than stage 4 and shook worse);
   stand policies are accepted only after a robot test.

## 7. Robot test checklist

- Pull and rebuild on the robot PC after every change in C++ or the yaml (the yaml is read at start, the C++ needs a build).
- Hard floor (on carpet it fell after 2.9 s). New walking policies: hanger first, then small sticks.
- Watch for: standing tremor (8-10 Hz shaking); in-place rotation with sticks released; behaviour right after a turn
  ends and right after WALK → STAND.
- Faults print `[ArtiH1] t=... s FAULT: ...`; the CSV `fault` column has bits 1 IMU, 2 motor link, 4 joystick,
  8 holding. A fall (tilt > `max_tilt` 0.7 rad) damps the joints and exits. On 11-20 all 8 Unitree motors went stale at
  71 s at once (bus / power); the hold worked.
- Logs: the run writes `arti_h1_olaf_run_<timestamp>.csv` with `t, phase, obs_0..79, q_des_*, action_*,
  pos_/vel_/tau_/temp_<joint>, imu_q*, imu_g*, imu_a*, fault, olaf_walk, est_x..est_vz, path_x/y/psi, contact_l/r,
  g0..g3` (g0..g2 = path vx, vy, wz while walking). Analyse with the real-log metrics in `humanoid_sim/CLAUDE.md`
  section 4 and the replay tools (`scripts/real2sim/walk_replay/`).

## 8. Controller-side fixes so far

| Date | Problem on the robot | Fix |
|---|---|---|
| 11-17 | servo started from the first q_des (jump); hold / servo hand-off; FOH continuity; stand-switch g | review fixes (servo ramps from the standing pose, hold under the servo lock, ...) |
| 11-20 | stand shook at ~9.6 Hz at 37.5 Hz low-pass | per-mode low-pass: stand 20 Hz, walk 37.5 Hz |
| 11-20 | fell right after WALK → STAND: the stand policy got walk's ±1 actions as its history | `olaf_switch_reset` (a(t), a(t−1) from the measured pose, `action_scale`) |
| 11-20 | STAND switch in single support folded the knees | switch at the next touchdown, g = 0 meanwhile, 1 s timeout |
| 11-24 | in-place yaw drift up to +13 deg/s | `ekf.freeze_gyro_bias_z: true` (same in training) |

## 9. Open issues

- Left turns with walk_10 + b_g,z frozen (11-24 tested right turns only) and STAND with the new stick shaping.
- Policies trained with series-compliance DR (walk_12/13, stand stage 4/5) misbehaved on the robot; next candidates are
  trained without it (humanoid_sim walk_15, stand stage 6).
- A yaw transient over the first ~2 s of walking (robot 11-24: walk_13 −18 deg, walk_10 −5 to −7 deg).
- The Unitree bus updates commands at 125 Hz (8 ms master period); the sim does not model it.
- Encoder zero errors: the robot's leg kinematics use encoder angles, the sim's use the true joint angles.
