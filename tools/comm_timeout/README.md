# Motor command-timeout and contactor inrush tests (ARTI-H1)

Two checks from the ARTI-H1 robot doc ("확인할 것") before H1-1. Both move or power motors: run them only yourself,
with the e-stop in reach. Nothing here changes a motor setting.

## 1. Command timeout: what a motor does when commands stop

| Part | File |
|---|---|
| Test program | `examples/src/hardware/motor/example_comm_timeout.cpp` |
| Motor settings it reads | `config/robot/ARTI-H1/motor.yaml` (read only) |

**Principle.** The program drives one motor at a slow constant velocity (kp = 0, kd > 0), then sends nothing for a gap,
then sends one zero-torque command and reads the position. Travel during the gap / (velocity × gap):

- about 1: the motor keeps running the last command for the whole gap (no timeout of its own),
- about 0: it stops or goes limp at once,
- in between: it stops after about ratio × gap (that is the timeout).

Each trial runs both directions and drives the motor back to its start, so it never moves more than
velocity × (run + largest gap) from where it started. The program refuses to start if that exceeds `--max-travel`.

Note: the Unitree driver sends its command packets with the protocol's timeout bit cleared (`TIMEOUT_ENABLE = 0` in
`unitree_driver.hpp`). The test measures the motor as the controller drives it today; whether to set that bit is a
separate decision (it is a motor-side timeout setting, so ask first).

**Setup.** Robot on the hanger, the leg free. Pick a joint whose free range is larger than the worst-case travel the
program prints, and put it near the middle of that range by hand first. The knee (id 7) and the ankle pitch (id 9) with the leg hanging work;
gravity makes the "return" slower but does not change the result. Do one GO-M8010-6 (RS-485) and one AK45-36 (CAN).

```bash
cd ~/humanoid_controller_olaf/build && cmake .. && make -j2 example_comm_timeout
# 1. dry run: no hardware is opened, a simulated motor with a 0.3 s timeout stands in (ratios ~1 up to 300 ms, then fall)
./examples/example_comm_timeout ../config/robot/ARTI-H1/motor.yaml 7 ./timeout_dry.csv --dry-run
# 2. left knee (id 7, GO-M8010-6, range 2.0 rad: start it mid-range), then left ankle pitch (id 9, AK45-36, range 1.25 rad)
./examples/example_comm_timeout ../config/robot/ARTI-H1/motor.yaml 7 ./timeout_go_m8010.csv --velocity 0.3 --max-travel 0.9
./examples/example_comm_timeout ../config/robot/ARTI-H1/motor.yaml 9 ./timeout_ak45.csv --velocity 0.15 --max-travel 0.5
```

Options: `--velocity` (joint rad/s, default 0.3), `--kd` (driver units, default the motor's kd), `--run-ms` (default
1000), `--gaps` (ms list, default 50,100,200,500,1000,2000), `--max-travel` (rad, default 1.0). Ctrl-C finishes the
current step, then the motor is left limp and shut down.

**Reading the result.** The table printed per trial is the answer; the CSV has every cycle (phase `run`, `after_gap`,
`limp`, `return`). `MISSED` means the motor did not answer within 10 cycles after the gap: write down whether it needed
a power cycle to talk again. Record for each motor type: ratio per gap, the timeout estimate, and whether it holds,
goes limp or brakes after the timeout. Put the result in the robot doc ("확인할 것") and tell the controller whether a
stalled computer leaves the joints running (that decides how fast the ESP32 must cut the coil).

## 2. Contactor inrush current (after the contactor is wired, H1-1)

No program: the current is measured with an instrument. The motor drivers' input capacitors charge through the
contactor the moment it closes; the peak must stay below the contactor's make rating and the BMS short-circuit trip.

1. Equipment: DC current clamp with a scope output (≥ 100 A, ≥ 100 kHz) or a shunt (≤ 1 mΩ) on the motor-side
   cable right after the contactor, a scope set to single trigger on the rising current.
2. Robot on the hanger, all motors connected, controller program **not** running (motors unpowered drivers only).
3. Battery at full charge (29.4 V): worst case.
4. Close the contactor once (re-arm on the ESP32), capture peak current and duration. Repeat three times with a
   minute between.
5. Compare with the contactor datasheet (make current) and the BMS short-circuit setting. If the peak is above either
   or the margin is under 2×, add precharge (see the robot doc) before going on.
