# GNSS 노드 C++ 재작성 (2026-11-12, PC 작업본 · 보드 미반영)

기존 Python `nomad_gnss`(node.py·ubx.py·rtk.py·rtk_control.py)를 C++로 다시 만들고, 적응형 GNSS 가중치에 쓸 수신 품질 정보를 추가한 것이다.

## 패키지
- `nomad_gnss_msgs` — 새 메시지 `GnssSignalQuality` (Pi 5 전용, 공용 `nomad_interfaces`는 건드리지 않음).
- `nomad_gnss` (ament_cmake) — 실행 파일 `receiver`(설치 경로가 기존과 같아 `run_gnss.sh`·`stop_trial.sh` 그대로 사용), `rtk_bridge`(GUI RTK 창용 stdin↔소켓 중계).

## 바뀐 점
| | 기존 Python | C++ |
|---|---|---|
| 요청 메시지 | NAV-PVT | NAV-SAT → NAV-DOP → NAV-PVT (모두 poll, 수신기 설정 쓰기 없음) |
| 토픽 | `/gps/fix`, `/gps/quality` | 같은 두 토픽(내용 동일) + `/gps/signal_quality` |
| 시각 검사 | Pi5 시계보다 조금이라도 미래면 버림 | `max_future_s` 0.2초까지 허용, 과거 2초까지 |
| 시각 문제 진단 | "stale/future"만 기록 | 버릴 때 `호스트 시계 − GNSS 시각` 값을 기록, 10초마다 수락/거부 수·차이 요약, 메시지에도 차이 포함 |
| RTK | Python 스레드·UNIX 소켓 | C++ 스레드·같은 소켓 규약(`/tmp/nomad-gnss-<uid>/rtk.sock`, JSON 한 줄) |

`/gps/signal_quality` 주요 값: 수신기 hAcc/vAcc/tAcc, 속도와 속도 정확도, 진행 방향, 보정 나이 구간, GDOP/PDOP/HDOP/VDOP, 추적·사용 위성 수, 사용 별자리 수, C/N0(상위4 평균·중앙·최소·35 이상 개수), 저고도 위성 수, 고고도인데 약한 위성 수(반사·가림 힌트), 의사거리 잔차 RMS, 위성별 배열, 수신−측정 시각 차이.

## 시험 (PC, ROS 2 Jazzy, 가짜 수신기)
- `test_ubx` — UBX 해석, Python과 같은 결과·GGA 문장.
- `test_rtk` — NTRIP·RTCM·제어 소켓(가짜 NTRIP 서버).
- `receiver_scenario <receiver>` — 의사 터미널 가짜 F9P + 실제 receiver 실행 파일: 토픽 계약, 미래 0.1초 수락/0.5초 거부, 3초 지난 값 거부, UTC 미확정, 복구, USB 분리 시 오류 종료.

## 남은 일
- Pi 5(Humble) 빌드·실제 수신기 응답 확인(NAV-SAT/DOP poll 응답)은 아직 안 함.
- GUI RTK 창은 아직 Python 중계(`python3 -m nomad_gnss.rtk_control`)를 부른다. C++로 바꾸면 GUI 명령을 `rtk_bridge`로 바꿔야 한다(공유 GUI 수정, 별도 승인).

## 시험 결과 (2026-11-12, PC Jazzy, 실제 실행)
- 작업공간: 세션 scratchpad `ws_gnss/src`(이 폴더 두 패키지 + `pi5/src/nomad_interfaces` 심볼릭 링크), `colcon build --base-paths src --packages-select nomad_interfaces nomad_gnss_msgs` 후 `nomad_gnss` — 경고 0.
- `test_ubx` 14/14, `test_rtk` 62/62(OpenSSL 포함; RTK 하위 작업의 OpenSSL 없는 빌드 63/63·ThreadSanitizer 경합 0), `receiver_scenario` 12/12 (`ROS_DOMAIN_ID=173 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`).
- 기존 Python 중계(`nomad_gnss.rtk_control.request`) → C++ 제어 소켓: status·INVALID_ACTION·INVALID_PORT·start·stop·종료 시 소켓 삭제 확인 → GUI RTK 창은 지금 명령 그대로 동작 예상(실제 GUI로는 미확인).
- Python과 다른 점: GGA에 NAV-DOP의 HDOP를 넣음(Python은 빈칸), 인증정보 길이를 UTF-8 바이트로 셈, chunk 크기 파싱 세부, JSON 키 정렬 순서, TLS 실제 연결 미시험.

---
# 융합: GNSS를 "느린 드리프트 보정"으로 (2026-11-12~13, PC·Pi5 별도 작업공간 시험 · 설치 안 함)

`nomad_localization`(Pi5 설치본과 sha 동일한 수정본_VIO감지 판에서 복사) 변경. `gnss_fusion_mode`로 기존(`window`)과 새 방식(`drift_correction`)을 고른다.

## 새 방식 동작
| 항목 | 내용 |
|---|---|
| GNSS가 고치는 것 | 지도 보정 x·y·yaw만. z·roll·pitch는 VIO 그대로. GNSS는 Ceres 창에 안 들어감 |
| 보정값 계산 | (VIO 안테나 위치, GNSS) 쌍을 0.5 m 이상 움직였을 때만 1개씩(각 fix 한 번만), 최근 100 m 구간을 Huber 강건 최소제곱 |
| yaw | 구간 10 m 이상 + yaw 1σ ≤ 4°(GNSS 오차 5 m 상관 반영)일 때만. 단독 측위 σ3 m면 약 100 m 주행 필요. 처음 정할 때는 내부 ENU만 즉시 맞추고 공용 출력(odom)은 기준점을 옮겨 그대로 둠 |
| 반영 속도 | 이동 1 m당 2 cm + 움직일 때 1 cm/s, yaw 0.2°/m + 0.2°/s. 정지 중 0 |
| 막는 것 | 자리 잡은 뒤 예측 위치와 5 m 넘게 다른 fix는 안 씀(`drift_innovation_gate_m`), 맞춘 보정이 현재와 5 m 넘게 다르면 안 따라감(`drift_max_follow_m`) |
| VIO 끊김 | `gnss_position_fallback` 기본 false → GNSS 위치로 바꿔 끼우지 않고 NO_POSITION(정지). window 모드는 기존대로 true |
| 적응형 σ | 하한(단독 3 m, DGNSS 1.5, float 0.8, fixed 0.3) ∨ 수신기 hAcc×1.5 ∨ 정지 중 실측 흔들림, × 위성 수 · C/N0(35 이상 개수, 상위4, 중앙값) · HDOP · 저고도 · 별자리 수 · 고고도 약신호 · 의사거리 잔차 · fix 종류/위성 구성 변화(5초 ×2) · VIO와 이동량 불일치(8초), 오를 땐 즉시·내릴 땐 30초. 10 m 초과 또는 위성<5·강한 위성<4·HDOP>4·불일치>6 m면 안 씀 |
| 토픽 순서 | fix/quality/signal이 다른 토픽이라 순서가 바뀔 수 있음 → 같은 시각 품질이 올 때까지 최대 0.3초 기다린 뒤 평가 |

상태(`/fusion/status`)에 gnss_sigma_m, gnss_fix_used, gnss_weight_reasons, gnss_rejected_fixes, drift_pairs, drift_fit, drift_fit_sigma_yaw_deg, drift_following, drift_target_offset_m, gnss_innovation_m 등 추가.

## 시험 결과 (실제 실행)
- `gnss_drift_test` 24/24 (적응형 σ: 15:04 기록 조건 hAcc 7.3 m → σ 11 m 사용 안 함, 10-29 창 안쪽 C/N0 13 → 사용 안 함 등).
- `drift_scenario`(가짜 VIO·GNSS, 실제 fusion_node): 정지 15초 GNSS 흔들림에 출력 0 cm, 2 m/s 110 m(VIO 방향 10° 틀림) 후 yaw 오차 <1°·ENU 오차 0.3~0.5 m·z 0, GNSS 20 m 튐에 따라간 양 0.1~0.2 m·잘못된 쌍 0, 다시 정지 0 cm. PC 3/3·Pi5 2/2 PASS.
- 실제 기록 재생(11-11 15:04, 185초 정지, 실제 VIO·F9P 단독, Pi5 설치 설정 그대로 + 모드만): window x 4.0·y 10.2·z 16.1 m, 최대 한 번 2.57 m / **drift x 0.12·y 0.27·z 0.04 m(= VIO 자체), 최대 0.08 m**. VIO 2.5초 끊김에 window는 GNSS_ONLY로 GNSS 위치를 끼움, drift는 NO_POSITION.
- 기존 시험(window 모드): ctest 4/4, vio_failure_scenario PASS, fusion_scenario 11개 모두 passed.
- 개발 중 발견·수정: 짧은 구간 yaw 오판 후 고정(→ yaw σ 기준), 튄 GNSS가 8초 뒤 쌍으로 들어감(→ 예측 위치 대비 5 m 게이트), yaw 전 방향 비교로 σ 과대(→ 거리만 비교), VIO 끊김 시 GNSS 위치 끼움(→ fallback 끔), Pi5에서 토픽 도착 순서로 σ 과대(→ 0.3초 대기·모름은 변화 아님).

## 미확인
- 실제 밖 주행(움직이는 실제 GNSS, C/N0 실측). 시뮬레이션 200 m 순환 재생은 안 함.
- 계수 값(위성·C/N0·HDOP 배수 등)은 실측 근거 2곳(10-29, 11-11) 외에는 보수적 추정.
- yaw는 단독 측위면 약 100 m 직진 전에는 정해지지 않음(그 전엔 VIO 방향).
