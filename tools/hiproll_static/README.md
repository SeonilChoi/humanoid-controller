# Hip roll static compliance test

Measures the series compliance around the hip roll joint directly on the jig (CAD `ARTI-H2/etc/hiproll_test/00_H2 hiproll
test asm.SLDASM`). The walking-data analysis gave hip roll 13.0 mrad/(N·m), but its split between hip roll and ankle roll
moved with the analysis settings; this test settles it.

| Part | File |
|---|---|
| Test program | `examples/src/hardware/motor/example_hiproll_static.cpp` (+ header-only core `hiproll_static.hpp`) |
| Sequence, gains, abort limits | `config/sysid/hiproll_static.yaml` |
| Analysis | `tools/hiproll_static/analyze_hiproll_static.py` |

## Principle

Both ends of the closed path are fixed: jig → pelvis plate → yaw motor / bearing → hip rotation part → roll output →
gearbox → roll housing → 01_hip part → pitch motor housing → clamp plate → jig. The test commands a torque, and the
program records:

- the encoder angle q_e,
- the reported torque τ,
- the roll-housing rotation relative to the pelvis, q_l: the rotation IMU on the roll housing back cover against the pelvis
  Xsens, projected onto the hip roll axis.

From these, δ = Δq_e − Δq_l and c = dδ/dτ. c covers the path from the pelvis IMU to the roll housing IMU, so it **includes
the tilt compliance of the hip yaw bearing** (the same scope as the walking analysis, which uses pelvis-referenced
kinematics).

## Run (robot PC)

```bash
cd ~/humanoid_controller_olaf/build && cmake .. && make -j2 example_hiproll_static
# 1. dry run first: no hardware is opened, a simulated rig stands in (all prompts answered automatically)
./examples/example_hiproll_static ../config/robot/ARTI-H1/motor.yaml ../config/sysid/hiproll_static.yaml ./hiproll_logs --leg L --dry-run --fast
./examples/example_hiproll_static ../config/robot/ARTI-H1/motor.yaml ../config/sysid/hiproll_static.yaml ./hiproll_logs --leg L --dry-run --fast --fault link@90
#    faults: torque velocity link pelvis temp other_torque comm_motor comm_imu, @ program time in s (procedure lifted:
#    90 s = inside load_check, 120-250 s = load); tauff_ignored / torque_overread @0 show the check-run verdicts;
#    wrong_direction @0 puts the one-sided stop on the other side (the check run must abort at the preload)
# 2. the real test, one leg per run
./examples/example_hiproll_static ../config/robot/ARTI-H1/motor.yaml ../config/sysid/hiproll_static.yaml ./hiproll_logs --leg L
./examples/example_hiproll_static ../config/robot/ARTI-H1/motor.yaml ../config/sysid/hiproll_static.yaml ./hiproll_logs --leg R
# 3. analysis (any PC with numpy + matplotlib; SciencePlots for the paper style: pip install SciencePlots)
python3 tools/hiproll_static/analyze_hiproll_static.py build/hiproll_logs/hiproll_<date>_<time>_L
```

### Procedure `lifted` (default, 12-02 jig with the foot plate)

**`lifted.raise_legs: false` (default since 12-02 afternoon):** no raising. Put the legs by hand in the measurement pose
before the start (hip roll on the clamp, hip yaw about 0, **both feet clear** of the foot plate and the jig, so the leg
hangs only on the hip); that pose becomes the joint zero (motor.yaml ranges apply around it). `start_hold` → Enter →
measurement (from `axiscal_pre` as below) → `end_hold` holds the legs; support them, then Enter damps every joint.
The table below is the `raise_legs: true` sequence.

The robot sits on the jig at the **joint zero** (20 / −40 / 20 deg seen from the floor; motor angle 0) with the hip roll
clamp **already attached**. The clamp is a **one-sided stop**: it only keeps the leg from swinging outward. So every
torque presses the leg outward into the stop, and the hip roll never goes below a small preload while it is
torque-controlled.

| Step | What the program does | Operator |
|---|---|---|
| start | `zero_mode: current`: the start pose becomes 0 (no homing); every joint holds it | robot at the zero pose, clamp on; checklist `y` |
| `start_hold` | holds | Enter = raise the legs |
| `move_to_pose` | **both legs** rise slowly to hip_pitch +25°, knee −50°, ankle_pitch −25° from the zero (= 45 / −90 / 45 deg seen from the floor). Minimum-jerk: zero speed at start and end, peak `move_speed` 0.1 rad/s, ~16 s | watch |
| `pose_hold` | holds | check clamp / IMU holder, Enter = start the measurement |
| `axiscal_pre` | 10 s still, hip roll swings 0.1 rad **away from the stop and back** (1 − cos, 0.2 Hz × 3), 10 s still | — |
| `baseline_pre`, `load_check`, `load_confirm`, `load`, `baseline_post` | as in the guide (below), but the torque steps are `load_direction` × [2, 4, 6, 8, 10, 8, 6, 4, 2] N·m and the rest level is the 2 N·m preload (seating, below). After the load the hip roll eases back to its pre-load angle (2 s) | Enter after the check run |
| `axiscal_post` | as `axiscal_pre` | — |
| `end_hold` | holds | Enter = lower the legs |
| `move_to_start` | both legs come down slowly to the start pose, then every joint is damped and the logs are closed | — |

- `lifted.load_direction` (default −1 for both legs) is the sign of the hip roll angle that pushes the leg **outward**:
  in the URDF the left axis is −x and the right +x in the pelvis frame, so outward is q < 0 on both sides. If it is wrong,
  the leg swings away from the stop at the preload of the check run and the seat limit (5°, below) stops it; the program
  then points at this key.
- **Seating (12-02).** At the baseline the leg may hang a little off the stop: on 12-02 (`hiproll_20261202_123037_R`)
  it was ~25 mrad off, the 0.5 N·m preload did not close the gap (the hanging leg's gravity torque balanced it first),
  and the leg moved as a whole until the 2° link abort. So the preload is now 2 N·m (gravity alone would need ~0.1 rad):
  method B moves q_des outward until the reported torque reaches it, which carries the leg across the gap onto the
  stop. Until then the link limit is `lifted.seat_link_rotation_deg` (5°, from the baseline_pre reference). Over the
  first 0.5 s of the first preload averaging window the link reference is taken again (printed and logged as
  `link_reference_seated` with the rotation used up so far), and from then on the normal 2° limit applies.
  `baseline_post` (the leg eases back to the pre-load angle, off the stop) goes back to the baseline_pre reference.
- An abort releases the hip roll load over 0.5 s: τ_ff to 0 and, whenever kp > 0 (method B, a partial A hand-back),
  q_des to the measured angle. (Before 12-02 evening B kept q_des past the measured angle here; `end_hold` then stepped
  the hip roll, the leg kicked at 0.54 rad/s and the velocity abort ended the run before lowering.)
- After an abort, `q` at a prompt or one Ctrl+C, the program keeps holding the legs (`end_hold`) and lowers them on
  Enter; only the motor checks stay active while they come down. `q` at that prompt or a second Ctrl+C damps at once
  (the raised legs then drop). A lost motor link damps at once.
- Analysis: δ is relative to the first preload hold of each repetition; only one torque sign is loaded, so the
  positive / negative comparison and the backlash estimate are empty (the analysis README says so).

`procedure: guide` keeps the original sequence below (free leg, clamp attached and removed mid-test, ± torque).

### Zero: no homing on the jig

Homing drives every joint against its stopper, which the jig does not allow. `zero_mode: current` (default, procedure
`lifted`) takes the start pose as 0, so the robot must be at the joint zero when the program starts. With `zero_mode: none` no zero is
set, and the drivers command and report the **raw encoder angles**: same axis and sign as after homing, unknown offset.
The test uses only changes (Δq_e, Δq_l, δ), so c is unaffected. In this mode:
- `hold_pose` must be `current`: every joint holds the pose it has at start.
- The motor.yaml min / max (which assume a homed zero) are replaced by start ± `relative_range` (hip roll 0.45 rad,
  others 0.3 rad), both for the command clamp and for the range abort.
- The analysis takes the URDF hip roll axis at hip yaw 0 and says so in its README.

`zero_mode: homing` (as example_sysid) is still there for a robot that is off the jig.

### Before the first real run

| Item | How |
|---|---|
| Dry run on the Jetson | the program was verified on the x86 dev PC only: run `--dry-run --fast` once to the end on the robot PC |
| Rotation IMU port | `./examples/example_imu ../config/robot/ARTI-H1/sensor_exp.yaml`, turn the roll housing by hand: the iAHRS that moves is `imu.rot_index`; put the label's model in `imu.rot_model` |
| Rotation IMU rate | in the same output the iAHRS samples must come well inside 50 ms (about 10 ms); otherwise the IMU timeout stops the test. The program also prints the measured interval at the end of every phase |
| Clamp hole alignment | after homing, at the hold pose (roll and yaw 0), the clamp plate holes must meet the rail without force. Forcing them preloads the joint: stop (`q`) instead |

The program walks through the guide's phases. Every phase keeps the control loop running (500 Hz) and logging while it
waits for the operator:

| Phase | What happens | Operator |
|---|---|---|
| (start) | checklist of guide section 1; **no homing** (`zero_mode: none`, the default): every joint holds the pose it is in | before starting: motors powered, tested leg put by hand where the clamp plate holes meet the rail (roll / yaw about 0), not clamped; type `y` |
| `axiscal_pre` | 3.1: 10 s still, hip roll q_des = q0 + 0.15 sin(2π·0.2 t) for 15 s, 10 s still. Walking gains | leg free, no clamp plate |
| `clamp_attach` | every joint holds | attach the clamp plate, Enter |
| `baseline_pre` | 3.2: 30 s still, clamped. The first 0.5 s set the link reference | — |
| `load_check` | the sequence clipped to ±4 N·m, once; one line printed per hold (target, τ_ff, reported τ, q_e, max link rotation) | watch |
| `load_confirm` | hip roll held as it is | check clamp / IMU / printed holds, Enter |
| `load` | 3.3: full sequence × 3, 10 s rest at 0 between repetitions (≈ 4 min) | watch |
| `baseline_post` | 3.4: 30 s still | — |
| `clamp_remove` | every joint holds | remove the clamp plate, Enter |
| `axiscal_post` | free motion again (did the IMU move?) | — |

Typing `q` + Enter at a prompt, or pressing Ctrl+C at any time, does the same as an abort: the hip roll torque ramps to 0
over 0.5 s, every joint is damped, and the program ends. A second Ctrl+C skips the ramp.

### Methods

- **A (`method: A`):** the hip roll gets kp = 0, kd = 0.5 N·m·s/rad (joint side), and τ_ff steps. Over 1 s, kp is
  handed from the walking value down to 0 at the start, and back up at the end (around the measured angle, so the torque
  does not jump). The Unitree command packet carries τ_ff (`unitree_driver.hpp` encode, bytes 3-4, joint torque / gear
  ratio). **On the robot (12-02, `hiproll_20261202_105935_R`) the motor did not apply it:** reported τ / τ_ff 0.002 at
  every step up to 10 N·m and q_e still, while the reported torque was normal in position mode. Why (firmware, mode) is not
  known yet. `load_check` prints τ_ff and the reported τ for each hold, and an "ignored" verdict now stops the test.
  The analysis reports their ratio.
- **Check-run verdict.** After `load_check` the program prints the reported τ / τ_ff ratio, dq_e/dτ and the reported
  torque projected to the largest step, with a recommendation:

  | Seen in `load_check` | Meaning | Do |
  |---|---|---|
  | reported τ follows τ_ff, q_e moves with the torque | τ_ff applied | Enter, continue |
  | reported τ ≈ 0, q_e does not move | τ_ff ignored by the firmware | the program stops by itself (abort, legs held, Enter lowers them); set `method: B`, run again |
  | reported τ / τ_ff > 1.05 | the 10 N·m step would read > 10.5 N·m, too close to the 11 N·m abort (in the dry run a 10 % overread aborted at that step) | `q`, raise `abort.torque` to 12 or lower the largest step to 9 N·m |

- **B (default since 12-02, `method: B`):** position command with kp at its walking value (80.1 N·m/rad). q_des = hold + τ*/kp + an integrator
  on the filtered reported torque (0.05 rad/s per N·m, at most 0.1 rad/s). q_des is frozen during each averaging window. q_des is
  kept inside the motor.yaml hip roll range (the same clamp the command gets, with anti-windup): a step that would need
  q_des past it holds at the range edge and is logged with the torque it really reached (dry run, c = 13 mrad/(N·m) and
  the 2 N·m seat: the 10 N·m step reads 9.1 N·m).

### Abort conditions (guide section 4)

| Condition | Limit (yaml `abort`) |
|---|---|
| tested hip roll reported torque | \|τ\| > 11 N·m |
| tested hip roll commanded torque kp (q_des − q) + τ_ff (q_des as sent, after the range clamp); independent of the reading, so a method-B loop on a low or offset reading cannot hide the real load | > 13 N·m (`command_torque`) |
| tested hip roll velocity | \|q̇_e\| > 0.5 rad/s |
| roll housing rotation vs pelvis (both IMUs; clamped phases, from the `baseline_pre` reference) | > 2° |
| pelvis IMU tilt (roll / pitch) change since `axiscal_pre` | > 1° |
| tested hip roll motor temperature | > 60 °C |
| any other joint | \|τ\| > 80 % of `rated_torque` |
| no new IMU sample (the drivers keep the last value, so a frozen value = lost link) | 50 ms |
| one motor's (q, q̇, τ) bit-identical (`motor_stale_time`; a still motor, above all a coarse CubeMars ankle, can repeat values for > 50 ms), or `MotorManager::comm_fault` | 0.5 s |
| (as example_sysid) position outside motor.yaml range, tracking error of held joints, driver error code | 0.3 rad |

`rated_torque` holds the URDF effort limits: 23.7 N·m is the GO-M8010-6 maximum torque, so 80 % = 19 N·m, ample for
holding the hanging legs (the hip motor model is inferred, not recorded; replace if the datasheet differs). The
link-rotation check uses the relative rotation (axis-free, so it does not depend on the axis calibration) **minus its
component about the vertical**: each AHRS has its own heading reference, and on 12-02 (`hiproll_20261202_111650_R`) the
pelvis Xsens heading ran at −0.17 deg/s on the bolted pelvis, so the total angle hit 2° after 12 s of an unloaded
baseline while the heading-free part stayed below 0.06°. The hip roll axis is horizontal, so a real housing rotation is
still seen in full; a yaw slip is not. `link_rot_deg` in the motors CSV is this heading-free angle (runs before 12-02
evening logged the total angle).
If the motor check still false-trips on a perfectly still motor, set `motor_stale_check: false`; `comm_fault` still guards
the link.

## Output of one run

`hiproll_<YYYYMMDD_HHMMSS>_<L|R>[_dryrun]/`, every stream on the host monotonic clock `t` (s since program start):

| File | Content |
|---|---|
| `<stem>_<phase>_motors.csv` | every loop tick: `seg` (still/sine/hold/baseline/handover/ramp/settle/avg/rest/wait/handback/abort), `rep`, `step`, `target_tau`; per joint `_qdes _tauff _kp _kd` (joint side), `_q _dq _tau _temp _err`; `link_rot_deg`, `pelvis_tilt_deg` |
| `<stem>_<phase>_imu_ref.csv`, `_imu_rot.csv` | one row per new IMU sample: `t, qw, qx, qy, qz` (sensor to world), `gx gy gz` (rad/s, sensor frame), `ax ay az`, `temp` |
| `<stem>_events.csv` | phase start / end, segment changes, references, operator input, aborts, temperatures |
| `<stem>_meta.json` | git commit (`git describe --dirty` at cmake time), method, gains, IMU types / devices / model / quaternion order, temperatures, phases, status, abort reason |
| copies | the test yaml, motor.yaml, sensor yaml, robot.urdf |

## Analysis output (`<run>/analysis/`)

| File | Content |
|---|---|
| `holds_<leg>.csv` | per averaging window: leg, phase, rep, step, target, direction, mean / std of τ, τ_ff, q_des, q_e, q_l, Δq_e, Δq_l, δ |
| `axis_cal_<leg>.json` | axis n in the rotation IMU frame and its angle to that IMU's z axis (the mount record puts z along the motor axis), slope q_l–q_e (and with the swing torque as a second regressor), off-axis rotation, rotation IMU time offset; pre and post |
| `fit_<leg>.json` | c for all / increasing / decreasing / positive / negative holds, per repetition with mean ± std, R², residuals, hysteresis, zero-torque jump (backlash), link rotation check, torque consistency (A: τ / τ_ff, B: τ / kp(q_des − q_e)), baselines |
| `fig_delta_tau_<leg>.pdf`, `fig_residual_<leg>.pdf` | SciencePlots science + ieee, black text, navy `#1F4E79` / accent `#B5523B` only |
| `README.md` | the run's record and results, with every anomaly the analysis found |

Notes on the analysis:

- **Time offset.** The guide asks for the cross-correlation of the two IMUs' angular rates, but the pelvis is fixed on the
  jig, so the pelvis IMU has no rate signal. The analysis instead correlates the rotation IMU's rate about n with the
  encoder rate. The resulting offset also contains any mechanical lag between the rotor and the housing.
- **Plain slope below 1.** The free leg hangs as a pendulum, so during the swing the joint carries a gravity torque, and a
  real compliance makes q_l lag q_e: slope ≈ 1/(1 + c·k_gravity). A plain slope below 0.95 is therefore not by itself an
  IMU fault. The second regression (q_l = a·Δq_e + β·τ) is a diagnostic. β is not a clean estimate of c, because the reported
  torque also contains rotor friction and inertia.
- **Frame of q_l (12-02).** q_l is taken in the rotation IMU frame (right difference R_rel0^T R_rel) without the
  component about the vertical. There the hip roll axis is fixed whatever the two AHRS headings do; in the reference
  frame it turned with their heading difference (`hiproll_20261202_133300_R`: 90° between axiscal_pre and
  axiscal_post, c 1.51 → 1.18 mrad/(N·m) once fixed, R² 0.80 → 0.93). On the robot n lands within 1.5–2.3° of the
  iAHRS z axis, as the mount record says, and moves 0.4° pre to post.
- **Axis direction.** The guide says "L +x, R −x". The URDF (`robot.urdf`: hip roll axis (−1, 0, 0) on both sides, right
  hip yaw origin rotated π about z) gives **L −x, R +x** in the pelvis frame. The analysis uses the URDF axis and reports
  the angle to it.
- **Dry runs.** A dry run's data are simulated. The run directory name, `meta.json` and the analysis README all say so.
  On the plant (c = 13.0 mrad/(N·m), 2 mrad backlash, IMU mount rotated arbitrarily) the analysis gives c = 13.0 from
  the positive-only and negative-only fits (13.15 from all holds, where the backlash adds to the slope), a 2.0 mrad
  intercept difference, and the axis within 0.01° of the URDF axis.
