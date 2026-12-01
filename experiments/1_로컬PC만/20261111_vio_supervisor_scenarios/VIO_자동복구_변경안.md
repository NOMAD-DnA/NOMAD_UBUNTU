# VIO 수치 실패 감지 · 자동 정지 · 자동 재시작 · 자동 재개 — 변경안

> **상태 (2026-11-11):** 1단계(1-B, 1-C) 14:22 Pi5 반영, 1-A(Basalt 수정)는 보류. 2단계(2-A, 2-B, 2-C, 2-D) Pi5·공유 GUI 반영. 2-B 복귀 대기는 사용자 요청으로 **3초→1초**. 2-A는 ZED IMU 대신 **OAK IMU**로 정지 판단, `restart_vio.sh`는 같은 잠금을 쓰므로 수정 없음. 실제로 만든 것과 검사는 `수정본_VIO감지_20261111/README.md`. 실제 VIO·실차 확인은 다음 시험.

- 작성: 2026-11-11. 사용자 결정: **실패 감지 시 차를 멈추고, VIO를 자동 재시작하고, 안정되면 자동으로 주행 재개.**
- 근거: 이 폴더의 Pi5 사본(`pi5/src`), 공유 GUI `remote/*.sh`. 보드는 아직 바꾸지 않았다. Pi5는 지금 꺼져 있어 일부는 켠 뒤 확인이 필요하다(맨 아래 "보드에서 먼저 확인할 것").
- 보드 실시간 코드는 C/C++로만 작성한다(작업 규칙).

## 0. 지금 무슨 일이 일어나는가

| 단계 | 지금 동작 | 근거 |
|---|---|---|
| Basalt가 특징점 하나를 고치다 값이 NaN/무한대가 됨 | 경고만 출력하고 **그 NaN 값을 그대로 특징점에 더함** (소스에 "나중에 처리" 주석) | `basalt/include/basalt/linearization/landmark_block_abs_dynamic.hpp:323-332` |
| 오염된 특징점이 다음 계산에 계속 쓰임 | 실패가 반복되고 위치가 날아감 (추정) | 11-10 18:39 실행에서 883회 |
| VIO 출력 | 검사 없이 계속 발행, 상태 신호 없음 | `basalt_ros/src/vio_publisher.cpp:120-139` |
| 융합 | 5 m/s 넘는 점프만 걸러내고 READY 유지 | `nomad_localization/src/fusion_node.cpp:772-798` |
| Pi4·Jetson | READY라서 계속 주행·지도 갱신 | — |

## 1단계 — 감지하고 바로 멈추기

### 1-A. Basalt: 실패를 세고, 오염된 값은 반영하지 않기
- 파일: `pi5: ~/nomad_ws/src/basalt_wrapper/basalt/include/basalt/linearization/landmark_block_abs_dynamic.hpp` (외부 라이브러리 사본, 로컬 수정)
- 변경:
  - 새 헤더 `basalt/utils/nomad_health.h`: 프로세스 전체에서 쓰는 실패 횟수 카운터(원자 정수) 하나.
  - 323-332행: 값이 NaN/무한대이면 카운터를 1 올리고 **이번 증분을 버린 채 함수를 끝냄**(특징점에 더하지 않음). 경고 문구는 그대로 둠.
- 효과: 한 점의 실패가 전체로 퍼지는 것을 줄일 수 있다(추정). 근본 원인 해결은 아님.

### 1-B. VIO 프로그램: 상태를 내보내기
- 파일: `basalt_ros/src/vio_backend.cpp`, `vio_publisher.cpp`
- 변경:
  - 새 토픽 **`/basalt/health`** (`diagnostic_msgs/DiagnosticArray`, 초당 10번, 시각 포함): 누적 실패 횟수, 마지막 출력 위치가 정상값인지, 마지막 출력 시각.
  - 출력 위치가 NaN/무한대이면 `/basalt/odom`으로 내보내지 않음.
- 의존 패키지에 `diagnostic_msgs` 추가.

### 1-C. 융합: VIO 상태가 나쁘면 위치를 무효로
- 파일: `nomad_localization/src/fusion_node.cpp` (+ `config/fusion_independent.yaml` 새 값)
- 변경:
  - `/basalt/health` 구독.
  - **VIO 실패 판정**: 최근 1.0초 안에 실패가 3회 이상, 또는 출력 위치가 비정상, 또는 `/basalt/health`를 받은 지 1.0초가 지남.
  - 판정되면 VIO를 끊긴 것과 똑같이 취급하고, **이 경우는 GNSS로 대신하지 않음** → 위치 무효 → 위치 상태 **WAITING**, 사유 `mode=VIO_FAILED`.
  - 새 설정값: `vio_failure_threshold: 3`, `vio_failure_window_s: 1.0`, `vio_health_timeout_s: 1.0`.
- **뒤쪽 정지는 새로 만들지 않음.** 위치 상태가 WAITING이 되면 Pi4 플래너가 0.3초 안에 정지 명령을 내고(기존), Jetson 지도도 갱신을 멈춤(기존).

## 2단계 — 자동 재시작과 자동 재개

### 2-A. 새 프로그램: VIO 감시기 (C++)
- 새 패키지: `pi5: ~/nomad_ws/src/nomad_vio_supervisor/` (실행 파일 `vio_supervisor`)
- 하는 일:
  1. `/fusion/status`의 `mode`를 봄. `VIO_FAILED`가 되면 재시작 절차를 시작.
  2. **차가 멈출 때까지 기다림.** ZED IMU(`/zed/zed_node/imu/data_raw`)로 판단: 회전 0.05 rad/s 이하, 가속도 크기가 중력 ±0.3 m/s² 안인 상태가 1초 이어지면 정지로 봄. 최대 10초 기다려도 정지가 안 되면 그래도 재시작(멈춘 상태가 아니라는 경고 기록).
  3. GUI의 'VIO 재시작'과 같은 순서로 재시작: VIO 프로세스 그룹에 SIGINT → 2초 뒤 SIGTERM → 2초 뒤 SIGKILL, `/fusion/vio_epoch` 새 값 발행, `run_basalt_cpp.sh`를 유선 전용 설정으로 다시 실행, `$run/vio.pid` 갱신(GUI 정지·재시작이 그대로 찾을 수 있게).
  4. **횟수 제한**: 재시작 사이 최소 10초, 5분 안에 최대 3번. 넘으면 재시작을 멈추고 위치 상태를 계속 WAITING으로 둠(사람 확인 필요, 로그에 사유).
- 같은 실행 디렉터리(`$run`)의 로그·PID 규칙을 따른다.

### 2-B. 융합: 재시작 직후 바로 READY로 돌아가지 않기
- 파일: `fusion_node.cpp`
- VIO가 새로 시작되거나 실패 판정이 풀린 뒤, **3초 동안 실패 없이 정상 위치가 이어져야** READY로 돌아감. 새 설정값 `vio_recovery_hold_s: 3.0`.
- 그사이에는 위치 상태 WAITING(사유 `mode=VIO_RECOVERING`).

### 2-C. 자동 재개
- **Pi4는 바꾸지 않음.** 플래너는 출력 허용이 켜진 채로 위치 상태가 READY로 돌아오면 다시 주행한다(기존 동작, 진단 F2 참고). 사용자 결정 "자동으로 재개"와 일치.
- 재개 시 플래너는 새 위치로 경로를 다시 계산한다(기존: 위치가 0.4m·0.4rad 넘게 바뀌면 이전 계산 결과를 버림).

### 2-D. 기동·정지 스크립트 (공유 GUI)
- `remote/start_pi_vio_fusion.sh`: 융합을 띄운 뒤 감시기를 함께 띄움(`$run/vio_supervisor.pid`).
- `remote/stop_trial.sh`: 정지 대상 목록에 `vio_supervisor` 추가.
- `remote/restart_vio.sh`: 사람이 누른 재시작과 감시기가 겹치지 않게, 감시기가 재시작 중이면 거부.
- 공유 GUI 수정이므로 마무리에 `feat/gui` 백업 대상(현재 이 PC에 GitHub 인증이 없어 백업은 보류될 수 있음).

## 주의할 점

1. **이미 틀어진 위치에 이어 붙을 수 있다.** 융합은 새 VIO를 "현재 위치"에 이어 붙인다. 실패 판정 전에 위치가 이미 틀어졌다면 틀린 채로 재개된다. 그래서 판정 기준(1초 3회)을 낮게 잡았다. 실제 시험 기록으로 기준을 조정해야 한다.
2. **팀 결정 변경.** 융합 코드는 지금 자동 재시작을 일부러 막아 두었다(`auto_restart` 금지, "모듈은 각자 관리"). 이번 안은 융합이 아니라 별도 감시기가 재시작하므로 그 금지 조항은 그대로 두지만, 팀에 알려야 한다.
3. **자동 재개의 위험.** 사람 확인 없이 다시 출발한다. 감시기 횟수 제한(5분 3번)을 넘으면 더 이상 재개하지 않는다.
4. **근본 원인은 아직 모른다.** 다음 시험 한 번은 VIO 디버그 기록을 켜서(`basalt_vio_config.json`의 `vio_debug`) 실패 직전 상태를 남길 것을 권한다.

## 바뀌는 파일 요약

| 보드 | 파일 | 단계 | 빌드 |
|---|---|---|---|
| Pi5 | `basalt_wrapper/.../landmark_block_abs_dynamic.hpp`, 새 `basalt/utils/nomad_health.h` | 1-A | basalt_wrapper + basalt_ros 재빌드 (시간 오래 걸림) |
| Pi5 | `basalt_ros/src/vio_backend.cpp`, `vio_publisher.cpp`, `package.xml`, `CMakeLists.txt` | 1-B | basalt_ros 재빌드 |
| Pi5 | `nomad_localization/src/fusion_node.cpp`, `config/fusion_independent.yaml` (src·~/nomad_ws/config 둘 다) | 1-C, 2-B | nomad_localization 재빌드 |
| Pi5 | 새 `nomad_vio_supervisor` 패키지 | 2-A | 새로 빌드 |
| 노트북(공유 GUI) | `remote/start_pi_vio_fusion.sh`, `stop_trial.sh`, `restart_vio.sh` | 2-D | 없음 |
| Pi4, Jetson | 없음 | — | — |

## 진행 순서 (각 단계 승인 후)

1. **PC에서 수정·검사**: 사본에 수정본을 만들고, 융합은 기존 시나리오 검사(`test/fusion_scenario.cpp`)에 "VIO 실패" 시나리오를 추가해 PC에서 돌려 봄. 보드 접속 없음.
2. **Pi5 반영**: Pi5를 켠 뒤 원본 백업 → 수정 파일 복사 → 빌드·설치(모터·센서 기동 없음).
3. **실험**: 정지 상태에서 시험을 시작하고, 일부러 실패를 만들기는 어려우므로 `/basalt/health`를 흉내 내는 시험 발행기로 판정·정지·재시작·재개 흐름만 확인. 실차 주행 확인은 그다음.

## 보드에서 먼저 확인할 것 (Pi5가 꺼져 있어 아직 못 함)

- VIO가 실제로 `basalt_wrapper`를 빌드한 라이브러리를 쓰는지(다른 경로의 Basalt를 쓰면 1-A 위치가 달라짐): `ldd ~/nomad_ws/install/basalt_ros/lib/libvio_backend.so | grep basalt`
- 보드의 소스가 이 사본과 같은지(SHA-256 대조).
