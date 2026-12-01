# VIO 수치 실패 감지(1단계) + 자동 재시작·재개(2단계) 수정본

> **2026-11-11 14:4x 2단계 Pi5 반영·빌드 완료.** 새 패키지 `nomad_vio_supervisor`, 복귀 대기 3.0→**1.0초**. 백업 `~/nomad_ws/log/vio_supervisor_stage2_20261111/`. Pi5 검사: vio_failure_scenario 9/9, supervisor_scenario 10/10. 실제 VIO·실차 동작은 다음 시험에서 확인. 아래 "2단계" 절 참고.

> **2026-11-11 14:22 Pi5 반영·빌드 완료.** 백업 `~/nomad_ws/log/vio_health_stage1_20261111/`. Pi5에서도 vio_failure_scenario 9/9 통과. 실제 VIO에서의 동작은 다음 시험에서 확인.

- 작성: 2026-11-11. 원본은 같은 상위 폴더의 `pi5/` 사본(보드에서 복사, `source_manifest.json` 해시). 변경 전체는 `stage1.diff`.
- 변경안 원문: `../VIO_자동복구_변경안.md`. 아래가 실제로 만든 것이다.

## 변경안과 달라진 점

- **Basalt 라이브러리는 고치지 않았다(1-A 보류).** 실패 문구는 Basalt가 표준 오류(stderr)로만 찍으므로, VIO 프로그램이 시작할 때 stderr를 감싸 그 문구가 나온 줄 수를 센다. 문구는 그대로 원래 출력으로 넘긴다. 그래서 Pi5에서 오래 걸리는 Basalt 재빌드가 필요 없다.
- 대신 "오염된 값을 반영하지 않기"는 이번에 하지 않았다. Basalt 수정이 필요해서다. 지금은 **감지해서 멈추는 것**만 한다.

## 바뀐 것

### basalt_ros (VIO)
| 파일 | 내용 |
|---|---|
| `include/basalt_ros/vio_health.hpp` (새 파일) | stderr 줄을 세는 버퍼(스레드 안전), 출력 상태 카운터 |
| `src/vio_backend.cpp`, `include/basalt_ros/vio_backend.hpp` | 시작 시 stderr 감싸기, 종료 시 원래대로. `/basalt/health`(DiagnosticArray) 0.1초마다 발행: `numerical_failures_total`, `nonfinite_outputs_total`, `published_outputs_total`, `last_output_finite`, `last_output_stamp_ns` |
| `src/vio_publisher.cpp`, `include/basalt_ros/vio_publisher.hpp` | 위치·자세·속도가 비정상값이면 `/basalt/odom`을 내보내지 않고 카운터만 올림 |
| `CMakeLists.txt`, `package.xml` | `diagnostic_msgs` 의존성 추가 |

### nomad_localization (융합)
| 파일 | 내용 |
|---|---|
| `src/fusion_node.cpp` | `/basalt/health` 구독. **VIO 실패 판정**: 최근 1.0초에 실패 3회 이상, 또는 마지막 출력이 비정상, 또는 상태 보고를 받은 지 1.0초가 지남. 판정되면 VIO를 끊긴 것으로 보고 **GNSS로 대신하지 않고** 위치·자세 무효 → 위치 상태 WAITING, 사유 `mode=VIO_FAILED`. 조건이 풀린 뒤 1.0초 동안(11-11 사용자 요청으로 3.0→1.0) 다시 문제가 없어야 해제(`mode=VIO_RECOVERING` 거쳐 READY). VIO 재시작으로 누적 횟수가 0으로 돌아가는 것은 실패로 보지 않음. 진단 토픽 `/fusion/status`에 `vio_failed`, `vio_failure_reason`, `vio_failure_events`, `vio_numerical_failures_total`, `vio_health_age_s` 추가 |
| `config/fusion_independent.yaml` (src와 `~/nomad_ws/config` 사본 둘 다) | `vio_health_required: true`, `vio_failure_threshold: 3`, `vio_failure_window_s: 1.0`, `vio_health_timeout_s: 1.0`, `vio_recovery_hold_s: 1.0` |
| `test/vio_failure_scenario.cpp`, `test/config/vio_failure.yaml` (새 파일) | 위 판정·해제 흐름 검사 |
| 기존 `test/config/*.yaml` | `/basalt/health`가 없는 예전 검사라 `vio_health_required: false` 한 줄 추가 |

- Pi4·Jetson·GUI는 바꾸지 않는다. 위치 상태가 WAITING이 되면 기존대로 Pi4 플래너가 정지 명령을 내고, READY가 되면 자동으로 다시 간다.

## 이 PC에서 한 검사 (ROS 2 Jazzy, x86 — 보드는 Humble, ARM)

| 검사 | 결과 |
|---|---|
| nomad_interfaces + nomad_localization 빌드 | 성공 (새 경고 없음) |
| 새 `vio_failure_scenario` 9항목 (정상 READY → 실패 3회 VIO_FAILED → 유지 중 VIO_RECOVERING → 1초 뒤 READY → 비정상 출력 → 해제 → 상태 보고 끊김 → 해제 → 재시작으로 카운터 0) | **9/9 통과** |
| 기존 `fusion_scenario` 11개 (vio_only, lifecycle, rejection, low_rate_vio, gnss_only, late_gnss, gnss_correction, corrected_fallback, initial_zero, initial_raw_yaw, initial_mag) | **11/11 통과** |
| stderr 세기 버퍼 단독 검사 (8스레드 × 250회) | 실패 줄 2000개 정확, 출력 4000줄 손실 없음 |
| basalt_ros 수정 파일 2개 컴파일 | 성공. 전체 링크는 이 PC의 Basalt가 ARM용 복사본이라 못 함 → Pi5 빌드에서 확인 필요 |

- 실제 VIO에서 문구가 정말 이 경로로 세어지는지, 보드(Humble)에서 빌드되는지는 Pi5에서 확인해야 한다.

## Pi5 반영 순서 (승인 후)

1. Pi5에서 원본 백업: `~/nomad_ws/src/basalt_ros`, `~/nomad_ws/src/nomad_localization`, `~/nomad_ws/config/fusion_independent.yaml`
2. 보드 원본이 PC 사본과 같은지 SHA-256 대조 (다르면 중단)
3. 수정 파일 복사 (보드 → 아니라 PC → 보드 방향, 이 단계만 보드에 쓰기)
4. 빌드: `colcon build --packages-select basalt_ros nomad_localization` (Basalt 라이브러리 재빌드 없음)
5. 시험: 정지 상태에서 시험 시작 → `/basalt/health`가 나오는지, `/fusion/status`에 `vio_failed=false`인지 확인. 이후 실제 주행 시험.

## 되돌리기
백업한 두 패키지와 설정 파일을 원래 자리로 복사하고 두 패키지를 다시 빌드.

---

# 2단계 — VIO 자동 재시작 + 자동 재개 (2026-11-11)

## 동작
1. 융합이 `/fusion/status`에 `mode=VIO_FAILED`를 낸다(1단계). 위치 상태 WAITING → Pi4 플래너가 정지 명령(기존).
2. **감시기 `vio_supervisor`**(Pi5, C++)가 VIO_FAILED가 **2초** 이어지면 재시작 준비. 이번 시험에서 VIO가 한 번이라도 정상(VIO_ONLY/FUSED)이었던 뒤에만 동작.
3. **차가 멈췄는지 확인**: OAK IMU(`/oak/imu/data`, Basalt가 쓰는 것과 같은 스트림, Basalt가 죽어도 Jetson에서 계속 옴)로 회전 0.05 rad/s 이하·가속도 크기 중력±0.3 m/s²가 1초 이어지면 정지. 10초 안에 확인 못 하면 그래도 재시작(로그에 사유).
4. 재시작: GUI 'VIO 재시작'과 같은 잠금 파일 2개(시험 정지·VIO 재시작)를 잡고, `$run/vio.pid`가 `run_basalt_cpp.sh` 프로세스 그룹인지 확인 후 그룹에 SIGINT → 2초 → SIGTERM → 2초 → SIGKILL. `/fusion/vio_epoch` 새 값 발행·`$run/vio_restart_epoch` 기록, 이전 `vio.log` 보존, `run_basalt_cpp.sh`를 유선 프로필로 새 그룹으로 실행, `$run/vio.pid` 갱신.
5. 융합은 새 VIO를 현재 위치에 이어 붙이고, 실패 조건이 풀린 뒤 **1초** 지나면 READY → Pi4가 **자동으로 다시 출발**(Pi4 변경 없음).
6. **제한**: 재시작 후 20초 동안 다시 안 함, **5분에 3번**까지. 넘으면 `LATCHED` — 더는 손대지 않고(VIO는 그대로) 융합은 WAITING 유지 → 사람이 확인.
- VIO 프로세스가 아예 꺼진 경우도 `/basalt/health`가 1초 끊겨 VIO_FAILED가 되므로 같은 경로로 다시 켜진다.
- 시험 정지 중이면(정지 잠금) 재시작하지 않는다. 실행 포인터(`/tmp/nomad_integrated_pi_run_dir`)가 다른 시험으로 바뀌면 LATCHED.
- 상태: `/vio_supervisor/status`(1초마다, state·reason·restarts_total 등), 로그 `$run/vio_supervisor.log`의 `[VIO_SUPERVISOR_RESTART]`, `[VIO_SUPERVISOR_LATCHED]`.

## 바뀐 것
| 위치 | 파일 | 내용 |
|---|---|---|
| Pi5 새 패키지 | `nomad_vio_supervisor/src/vio_supervisor.cpp`, `config/vio_supervisor.yaml`, `CMakeLists.txt`, `package.xml` | 위 감시기. CMake는 nomad_localization과 같은 방식(Humble 메시지의 Python 생성기 링크 제외) |
| | `test/supervisor_scenario.cpp`, `test/run_supervisor_scenario.sh`, `test/fake_basalt.sh` | 가짜 Basalt 그룹으로 흐름 검사 (임시 폴더·localhost만) |
| Pi5 nomad_localization | `fusion_node.cpp` 기본값, `config/fusion_independent.yaml`(src·`~/nomad_ws/config` 둘 다), `test/config/vio_failure.yaml`, `test/vio_failure_scenario.cpp` | 복귀 대기 3.0→1.0초 |
| 공유 GUI | `remote/start_pi_vio_fusion.sh` | 융합 뒤 감시기 실행(`$run/vio_supervisor.pid`, 설치 안 됐으면 건너뜀), 끝에 `vio_supervisor RUNNING/EXITED/NOT_INSTALLED` 출력 |
| | `remote/stop_trial.sh` | 정지 대상에 `pi5:vio_supervisor` 추가(명령에 `nomad_vio_supervisor` 포함 확인), 남은 프로세스 검사 목록에 `vio_supervisor` |
- `restart_vio.sh`는 바꾸지 않음: 같은 잠금 파일을 쓰므로 감시기가 재시작 중이면 GUI 버튼은 `restart_busy`로 거부되고, 반대도 같다.
- GUI 변경 전 사본 `gui_before_20261111/`, 변경 내용 `gui_stage2.diff`.

## 검사
| 검사 | PC (Jazzy x86) | Pi5 (Humble ARM) |
|---|---|---|
| nomad_vio_supervisor 빌드 | 성공 | 성공(경고 0). 첫 두 번은 Humble 메시지 Python 링크 오류 → CMake 수정 |
| supervisor_scenario 10항목 (정상 전 실패 무시 → 움직이는 중 대기 → 정지 확인 후 재시작 → 옛 그룹 종료·새 그룹·pid·epoch 일치 → 쿨다운 → 정지 미확인 시간초과 재시작 → 제한 초과 LATCHED·VIO 그대로) | 10/10 | 10/10 |
| vio_failure_scenario 9항목 (복귀 1초) | 9/9 | 9/9 |
| 공유 GUI 오프라인 검사 (network_profile, board_time, vio_restart_control, control, launcher, monitor_relay, recording_ui) | 60 통과 | — |

- 실제 Basalt·OAK·실차에서의 재시작, GUI 시작·정지 스크립트의 실제 실행은 **아직 확인 안 함**(다음 시험).

## 되돌리기 (Pi5)
- `~/nomad_ws/log/vio_supervisor_stage2_20261111/before_src_config.tgz`를 `~/nomad_ws`에서 풀고 nomad_localization 재빌드(또는 `before_bin/fusion_node`), `src/nomad_vio_supervisor`·`install/nomad_vio_supervisor`·`build/nomad_vio_supervisor` 삭제 → 시작 스크립트가 `NOT_INSTALLED`로 건너뜀.
- 공유 GUI: `gui_before_20261111/`의 두 파일로 되돌림.
