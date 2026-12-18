# 컨트롤러·시스템 식별 정보 (체크리스트 B, C 일부)

논문: Hidden series compliance in a geared-actuator biped identified from encoder and inertial sensor consistency

작성: 2026-11-30. 출처는 `humanoid_controller` 저장소(브랜치 `arti-h1-olaf`)의 코드와 git 이력, 11-21 실물 로그,
`humanoid_sim`의 env cfg, 옛 `arti_h1` 프로젝트 JOURNAL(휴지통 사본
`/opt/isaac/.Trash-1000/files/arti_h1_server/logs/tuning/JOURNAL.md` 335–378행)이다.
**[추정]** 표시는 기록에 명시되지 않아 직접 확인이 필요한 내용이다.

---

## B1. 유효 게인의 근거

### 명령 게인 (`config/robot/ARTI-H1/motor.yaml`, 10-23부터 11-21까지 동일)

- Unitree 드라이버 게인은 로터 쪽 단위다. 관절 쪽 = 드라이버 값 × 기어비² (6.33² = 40.07).
  - 엉덩이 yaw / roll / pitch: kp 2.0, kd 0.025 → 관절 쪽 80.14 N·m/rad, 1.00 N·m·s/rad
  - 무릎: kp 2.5, kd 0.025 → 관절 쪽 100.17, 1.00
- CubeMars 발목 pitch / roll: 출력축 기준 kp 30, kd 0.5 (변환 없음)

### 식별 결과 (JOURNAL 10-23 "FINAL SYSID FIT")

시뮬레이터에 반영된 값: `humanoid_sim/.../tasks/direct/base/arti_h1_env_cfg.py`의
`ARTI_H1_JOINT_STIFFNESS`, `ARTI_H1_JOINT_DAMPING`.

| 관절 | 명령 kp | kp 배율 | 유효 kp | 명령 kd | kd 배율 | 유효 kd |
|---|---|---|---|---|---|---|
| hip_yaw | 80.14 | 1.0 | 80.14 | 1.00 | 1.15 | 1.152 |
| hip_roll | 80.14 | 0.9 | 72.13 | 1.00 | 1.3 | 1.302 |
| hip_pitch | 80.14 | 0.9 | 72.13 | 1.00 | 1.0 | 1.002 |
| knee | 100.17 | 1.0 | 100.17 | 1.00 | 1.3 | 1.302 |
| ankle_pitch | 30 | 1.0 | 30 | 0.5 | 0.6 | 0.30 |
| ankle_roll | 30 | 0.9 | 27 | 0.5 | 0.8 | 0.40 |

**원고 2.1절 주의:** hip_yaw의 유효 kp는 72가 아니라 80이다. 0.9배는 hip_roll, hip_pitch, ankle_roll에만 적용된다.
"80/80/100/30/30 → 72/72/100/30/27"처럼 다섯 묶음으로 쓰면 hip_yaw가 틀리게 읽히므로 6개 관절로 나눠 적는다.

### 같은 피팅에서 나온 나머지 값 (시뮬 actuator model)

| 관절 | delay (ms) | armature (kg·m²) | Coulomb (N·m) |
|---|---|---|---|
| hip_yaw | 17 | 0.005 | 0.2 |
| hip_roll | 15 | 0.005 | 0.15 |
| hip_pitch | 15 | 0 | 0.1 |
| knee | 15 | 0.01 | 0.1 |
| ankle_pitch | 10 | 0.02 | 0.3 |
| ankle_roll | 15 → 10 (10-24 보행 로그로 수정) | 0.02 | 0.2 |

### 식별 방법

1. 실물을 고정한 채 `examples/src/hardware/motor/example_sysid.cpp`(설정 `config/sysid/ARTI-H1.yaml`)로
   관절별 step / chirp / sweep / replay 시험을 했다. 1 kHz 루프, 안전 박스와 중단 기능 포함, 48개 시험 모두 완료.
2. 각 실물 CSV를 시뮬레이터(고정 베이스, physics dt 1/240 s, implicit PD)에서 같은 명령으로 재생하고,
   관절 유형별로 delay, armature, Coulomb 마찰(implicit target shift + stiction), viscous, kp 배율, kd 배율을
   그리드 탐색으로 맞췄다(`arti_h1/scripts/tuning/sysid_sim.py`, 2160 env 병렬).
   자체 검증: 시뮬 로그에서 알려진 파라미터를 복원했다.
3. 손실은 **위치만** 썼다. CubeMars 토크 추정값의 크기가 시뮬 토크와 맞지 않았고, 토크 항(가중치 0.1)을 넣었을 때
   잘못된 해가 골라졌기 때문이다.
4. 현재 게인으로 측정한 로그 36개를 피팅하고 관절 유형별 중앙값을 택했다. 위치 rms 오차는 0.8–6 mrad(스윙 진폭의 1–4 %).

### 측정 응답 (10-23 두 번째 측정, 현재 게인)

- step: 지연 14–22 ms, 90 % 상승 42–74 ms, 정상상태 오차 1–7 mrad
- sweep: 진폭 89–99 % (발목은 2 rad/s에서 107–110 %, 약한 오버슛)
- 보행 궤적 replay: 진폭 96–113 %, 모든 관절에서 지연 27–34 ms

### 신뢰도 한계

- 10-23 첫 측정(Unitree kp 10 드라이버 단위 = 관절 쪽 400)에서는 kp 배율에 대한 손실이 거의 평평했다.
  배율이 그리드 끝 1.6까지 가도 rms 차이가 0.5 mrad 미만이어서 식별되지 않았다.
  0.9배는 게인을 지금 값으로 낮춘 뒤 다시 측정한 두 번째 피팅의 결과다.
- Coulomb 마찰은 시험 종류에 따라 달랐다(chirp 0.1, step / sweep 0.4–0.8 N·m, 첫 측정 기준).

### 자료 위치

- 체크리스트의 `arti_h1/scripts/tuning/sysid_analyze.py`는 이 PC에서 찾지 못했다. 실제 피팅 스크립트 이름은
  `sysid_sim.py`이며, 원래 `arti_h1` 프로젝트는 휴지통 사본에 JOURNAL만 남아 있다.
  피팅 결과 폴더 `logs/sysid_real2/fits2`도 찾지 못했다(서버에 남아 있는지 확인 필요).
- 원본 측정 로그: 개발 PC의 `humanoid-ws-logs/sysid_logs_3042d60_20261023_updated.zip` (12-18에 git 기록에서 삭제됨).
  이전 게인으로 측정한 파일이 섞여 있으므로 CSV 헤더의 `kp_driver` / `kd_driver`로 현재 게인 파일만 고른다.
- 측정 프로그램: 커밋 a54e5be (`example_sysid.cpp`, `config/sysid/ARTI-H1.yaml`).

---

## B2. 토크 추정 방식

로그의 `tau_*`는 **모터 드라이버가 보고한 값**이다. 컨트롤러에서 전류 × 토크 상수 계산을 하지 않는다.

- **Unitree** (`hardware/motor/include/motor/driver/unitree_driver.hpp:168`)
  - 모터 피드백 패킷의 토크 필드(로터 쪽 N·m, Q8 고정소수점 = 정수 ÷ 256)를 받아
    **기어비 6.33과 축 부호만 곱한다.** 기어 효율 보정은 없다.
- **CubeMars** (`hardware/motor/include/motor/driver/cubemars_driver.hpp:157`)
  - MIT 모드 CAN 응답의 12비트 토크 값을 ±34 N·m 범위로 선형 변환한 출력축 토크다. 축 부호만 곱한다.
- **토크 상수:** 코드에 없다. 두 모터 모두 데이터시트에서 확인해야 한다. 펌웨어가 상전류(q축 전류)로 토크를 계산한다고
  보는 것이 일반적이나 **[추정]**, 제조사 문서로 확인 필요.
- **검증 근거**
  - 10-24 정지 서기 로그: 토크 읽은 값 ÷ (kp × 위치 오차) = 1.02–1.17 → 읽은 값이 게인 모델과 대체로 일치.
  - 10-24 보행 로그: q_eff = pos + (tau + kd·vel) / kp 가 엉덩이·무릎에서 q_des를 2 제어 주기, 발목에서 1 제어 주기 늦게 따라감.
  - 반면 10-23 피팅에서는 CubeMars 토크의 크기가 시뮬과 맞지 않아 손실에서 제외했다(B1).

---

## B3. 11-21 로그 녹화 정보

| 항목 | 값 |
|---|---|
| 브랜치 | `arti-h1-olaf` |
| 커밋 | **fc353ed** (2026-11-21 09:40 +0900, "olaf: walk policy -> walk_10 agent_480000") |
| 보행 정책 | `agent_olaf_walk_smooth_480000.onnx` (walk_10 agent_480000: walk_09 agent_1944000의 부드러움 미세조정, action rate 15 / acc 3) |
| 서기 정책 | `agent_olaf_stand_smooth_72000.onnx` (stand_07 agent_72000: 서버 agent_1056000의 부드러움 미세조정, rate 10 / acc 3) |
| 출력 저역통과 | 보행 37.5 Hz (학습과 동일), 서기 20 Hz |
| 출력 slew 제한 | 5.24 rad/s |
| 접지 허용 오차 | 0.012 m |
| 자이로 z 바이어스 | **자유 추정** (`freeze_gyro_bias_z`는 11-24에 추가됨) |

근거: 11-21 로그를 올린 커밋 4개(ffaa13d → 613c02b → 18f9b51 → e7ab4fe, 09:52–10:03, 로봇 PC에서 커밋)가
모두 fc353ed 바로 위에 이어져 있다. 로봇 PC에 커밋하지 않은 수정이 있었는지는 git으로 알 수 없다.

로그 원본: 개발 PC의 `humanoid-controller-arti-h1-logs-all-history.zip` 안 `arti_h1_olaf_run_20261121_<HHMMSS>.csv` (12-18에 git 기록에서 삭제됨. 위 커밋 ID는 그 전 기록 기준).
`humanoid_sim/data/real_logs/`에도 사본이 있다.

---

## B4. 095050 로그를 분석에서 뺀 이유

- **카펫 위에서 찍었다.** 나머지 3개(095329, 095641, 100031)는 딱딱한 바닥이다(`humanoid_sim/CLAUDE.md`).
  시뮬 지면은 강체이므로 비교 조건이 다르다.
- 길이 15.2 s. 12.3 s 동안 서 있다가 WALK로 바꾼 뒤 **2.9 s 만에 넘어졌다**(보행 구간 약 3 s).
  분석에 쓸 보행 데이터가 거의 없다.

---

## B5. 접지 판정 방식 (`robot/src/robots/ARTI_H1.cpp:1239–1243`)

1. 매 제어 주기(50 Hz)마다 InEKF를 propagate한다(자이로, 가속도).
2. 엔코더 각도로 계산한 다리 정기구학으로 IMU 기준 발바닥 중심 위치 s_i를 구한다.
   발바닥 중심은 foot link 원점에서 (−0.026, 0, −0.051) m.
3. s_i를 추정 자세 R로 월드 방향으로 돌린다.
4. **두 발바닥 중 낮은 쪽보다 높이 차이가 12 mm 미만인 발을 접지로 본다.** 따라서 적어도 한 발은 항상 접지다.

- 힘·토크 센서나 모터 토크는 쓰지 않는다.
- 이 판정이 InEKF의 contact update와 로그의 `contact_l/r`에 그대로 쓰인다.
- 학습 환경(`ArtiH1OlafEnv._estimate`, `est_contact_tolerance`)과 같은 방식이다. 11-21 이후 이 코드는 바뀌지 않았다.

---

## C. 하드웨어 정보 중 기록으로 알 수 있는 부분 (최종 확인 필요)

### C1. 액추에이터

| 위치 | 모델 | 근거 | 사양 |
|---|---|---|---|
| 엉덩이 yaw / roll / pitch, 무릎 (8개) | Unitree GO-M8010-6 **[추정]** | 기어비 6.33, 시뮬 토크 한계 23.7 N·m, 통신 프로토콜 상수(kp/kd 스케일 25.6, Q8 토크)가 이 모델과 일치. 모델명이 기록에 명시된 적은 없음 | 기어비 6.33, 최대 23.7 N·m (시뮬 값) |
| 발목 pitch / roll (4개) | CubeMars AK45-36 | JOURNAL 10-19, 사용자 제공 | 36:1, 24 V, 무부하 52 rpm (5.45 rad/s), 정격 40 rpm. 정지 토크 24 N·m과 직결(링크 없음)은 "확인 필요"로 남아 있음 |

- 통신: Unitree 8개는 RS485 버스 하나, 주기 8 ms (125 Hz). CubeMars는 CAN(`can1`), 주기 1 ms.
- 감속기 종류, 정격 토크: 데이터시트로 확인 필요.

### C3. IMU

- Xsens MTi-3 (`sensor.yaml`의 type `xsens_mti`, `/dev/Xsens`, 115200 baud)
- 골반(pelvis) 장착, 위치 (0.04688, 0, 0.34667) m (pelvis 좌표계), 자세 회전 없음. 11-21 설정에서도 같은 값.
- 10-24 측정: 자이로 노이즈 0.30 / 0.61 / 0.19 deg/s (서 있을 때 모터 진동 포함), 자이로가 자세 출력보다 약 1 제어 주기(약 15 ms) 늦음.

### C4. 실험 조건 (11-21 로그의 g0..g2에서 계산)

바닥: 셋 다 딱딱한 바닥. wz는 +가 좌회전.

| 로그 | 길이 | 보행 시간 | vx (m/s) | vy (m/s) | wz (rad/s) | 회전 시간 (|wz| > 0.05) | 끝 |
|---|---|---|---|---|---|---|---|
| 095329 | 63.0 s | 53.6 s | 0 – 0.080 | ≈ 0 | 0 – 0.35 | 3.1 s | 보행 중 넘어짐 |
| 095641 | 93.1 s | 76.8 s | −0.013 – 0.102 | ≈ 0 | −0.18 – 0.40 | 16.1 s | 보행 중 넘어짐 |
| 100031 | 84.2 s | 76.5 s | −0.037 – 0.083 | −0.016 – 0.067 | −0.26 – 0.40 | 11.6 s | 보행 중 넘어짐 |
| (095050, 제외) | 15.2 s | 3.0 s | 0 – 0.127 | −0.038 – 0 | ≈ 0 | 0 | 카펫, 보행 중 넘어짐 |

- 네 로그 모두 보행 중 넘어지면서 끝났다(마지막 기울기 40–43°).
- 095329, 100031, 095050의 `fault` 열에 비트 4(조이스틱)가 잠깐 나타난다.
- 명령 범위(학습과 동일): vx −0.12 – 0.15 m/s, vy ±0.068 m/s, wz ±0.4 rad/s. 조이스틱 입력을 학습 기준 키 범위로 투영한 값이 g0..g2다.

---

## 여기서 줄 수 없는 것

- D 항목 전부(저자, 소속, 연구비, AI 사용 문구 등)
- C2 재료와 브래킷 형태, C5 사진, C6 정적 하중 시험
- 두 모터의 토크 상수와 감속기 종류 (데이터시트)
- `logs/sysid_real2/fits2` 피팅 결과 파일 (서버 확인 필요)
