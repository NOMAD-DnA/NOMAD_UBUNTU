# nomad_control_cpp 작업·배포 기록

2026-12-04에 README.md에서 옮긴 날짜별 기록입니다. 문장은 옮기기만 했고 고치지 않았으므로 당시 설정·시험 개수가 지금과 다를 수 있습니다. 현재 설정은 README.md와 `config/*.yaml`을 기준으로 보세요. 본문의 '아래 …'·'위 …' 절 참조 중 이 파일에 없는 절은 README.md에 있습니다.

커밋 기록 표는 맨 아래 '작업 내역'에 있습니다. 새 커밋 기록 줄도 그 표에 붙입니다.

## 리팩토링 기록 (2026-11-19 ~ 11-20)

### 통신 상태를 한 클래스로 (2026-11-19, 리팩토링)

차 동작, 로그 줄, `status_json`, 설정 이름은 바뀌지 않습니다. 제어 노드 곳곳에 흩어져 있던 LPP 통신 상태를 `include/nomad_control_cpp/link_monitor.hpp`의 `LinkMonitor` 하나로 모았습니다.

- **모은 것:**
  - 1초 통신·제어 주기 창(`link_stats.hpp`의 `LinkStats`를 품음)
  - 마지막으로 받은 명령 시각과 '명령이 이어진 시간'(간격 0.15초 넘으면 다시 셈)
  - 끊김 표시와 끊김 뒤 재출발 대기(`planning.link_resume_stable_s`)
  - `link_trace`를 찍을지 정하는 규칙과 줄 내용
- **노드가 부르는 곳:**
  - 명령 수신: `onCommand`, 받아들인 명령: `onAccepted`
  - 끊김·무효 입력: `onLost`. 끊김이 아닌 정지(운영자·전역 STOP, RESET, 재개, 시작, 감속 취소): `clearPause`. 플래너 STOP은 11-19에는 `clearPause`였고 11-20부터는 `onPlannerStop`(대기를 지우지 않고 `[LPP_BACK]`용으로 기록만). 거부된 이동 명령: `onRefused`, RESET: `endOutage`
  - 매 제어 주기: `onControlTick`, 매 플래닝 주기: `updateFlow`, 재출발 판단: `resumeWaiting`
  - 상태값: `roll`/`last`, 로그: `traceDue`/`traceFields`
- **시험:** 지금까지 ROS 시험으로만 확인하던 재출발 대기를 단위 시험 `field_diagnostics`로도 확인합니다.
  - 끊김 뒤 늦은 명령 하나로는 출발하지 않음
  - 0.3초 이어진 명령으로 대기가 끝남
  - 0.15초 넘는 간격이나 살아 있는 명령이 없으면 다시 셈
  - 정지·리셋은 대기를 풂, 0초 설정이면 기다리지 않음
  - `link_trace` 규칙과 글자 형식

### 상태값·1초 로그 줄 만드는 부분 나누기 (2026-11-19, 리팩토링)

`publishStatus`(약 230줄)를 역할별 함수로 나눴습니다. 코드 줄은 옮기기만 했습니다.

- **나눈 함수:**
  - `publishTextStatus`: `~/status` 텍스트 줄
  - `baseStatusJson`: 상태·모드·안정·키보드 시간 값·raw/보정 한계
  - `addVescStatus`: ESC 온도와 VESC 값
  - `addStopOutputStatus`: 정지 출력과 오래 유지 경고 `[HOLD_LONG]`
  - `addLinkStatus`: 통신 창
  - `addPlanningStatus`: 플래닝·감속 정지·미끄러짐
  - `logStatusTraces`: `control_trace`·`vesc_trace`·`link_trace`
- **같은지 확인:** 바꾸기 전후의 실제 `controller_node`를 배포 설정 4개로 띄워 비교했습니다. 결과는 다음과 같습니다.
  - `status_json` 키 147개, 값의 형식, 시간에 따라 변하는 것을 뺀 값이 모두 같음
  - 텍스트 상태 줄이 같음
  - `control_trace` 수가 같음
  - JSON 객체는 키를 정렬해 내보내므로, 어느 함수가 키를 넣는지는 결과에 영향이 없습니다.
- **의도한 변경 하나:** `control_trace`·`vesc_trace`의 1초 간격을 ROS 시계 대신 단조 시계로 잽니다(`trace_summary.hpp` `PeriodGate`).
  - 전에는 `RCLCPP_INFO_THROTTLE`이 'ROS 시각 ≥ 마지막 + 1초'일 때만 찍었습니다. 그래서 Pi4 시계를 뒤로 맞추면 그 차이만큼 두 줄이 안 나와, GUI의 제어기 표시가 '미수신'이 될 수 있었습니다(Pi4 시계는 며칠씩 틀려 손으로 맞춘 적이 있음).
  - 평소에는 같습니다. 첫 줄은 바로 찍고, 그 뒤 1초마다 두 줄을 함께 찍습니다.
- **시험:** 단위 시험 `field_diagnostics`(`PeriodGate`), ROS `deployed_config_ros`(두 줄이 1초에 한 번).

### 출력 단계 떼어 내기 (2026-11-20, 리팩토링 5b)

11-17에 보류했던 5b입니다. 차 동작은 그대로입니다. 다음 동작 수정('감속 중 실제 제동', 평지 유지 전류)이 정확히 이 부분을 고치므로, 그 전에 ROS 없이 시험할 수 있게 떼어 냈습니다.

- **옮긴 것:** `controller_node.cpp`의 `releaseMotor`·`publishOutput`가 하던 결정을 `motor_output.hpp` `MotorOutputStage`로 옮겼습니다.
  - 구동 중인지 여부(`driving_`), 구동할 때만 부하 샘플을 받는 것(`observeTelemetry`)
  - 정지 출력(핸드브레이크·브레이크·0 A)과 퍼블리셔가 없을 때 0 A로 대신하는 규칙
  - 재출발 기록(`[RESTART_TRACE] start from= hold_s= stop_a=`)에 쓸 직전 정지 상태. `StopOutput::onDrive` 전에 잡습니다.
  - VESC 고장 경고와 `[STOP_OUTPUT] handbrake hold` 줄을 한 번만 찍게 하는 표시
- **노드에 남은 것:** 입력 만들기(`stopOutputInput`), 토픽 보내기와 로그 찍기(`publishMotorCommand`). 순서는 예전과 같습니다(서보 → 재출발 기록 → 정지 출력 로그 → 모터 토픽).
- **같은지 확인:**
  - 6ab4442의 옛 논리를 그대로 옮긴 비교용 코드와 새 클래스에 같은 무작위 입력을 넣었습니다.
  - 3,000번 실행, 211만 건(핸드브레이크 시작 약 9만, 브레이크 약 21만, 0 A 약 9만, 재출발 약 28만, 고장 경고 약 1만 2천)을 비교했고, 보내는 토픽·값·로그가 하나도 다르지 않았습니다.
  - ROS 시험 전체와 GCC 11 확인도 통과했습니다.
- **다른 작은 변경:**
  - `output()`이 출력 종류를 `switch`로 모두 다룹니다. 출력 종류가 새로 생기면(예: 감속 중 제동) 컴파일러가 경고합니다.
  - `stop_output.hpp`의 중앙값 계산에서 `std::sort`를 5개 이하용 삽입 정렬로 바꿨습니다. 결과는 같습니다(값이 모두 유한). PC의 GCC 13이 새 시험에서 잘못된 배열 경계 경고를 내서 바꿨습니다.
- **독립 검토:** 검토자가 원래 코드 원문을 그대로 넣은 별도 비교(4,000번, 294만 건)에서도 차이가 없었습니다. 시험이 놓치던 세 가지(직전이 브레이크일 때의 재출발 기록, `moved_erev`, 같은 정지 안에서 핸드브레이크를 다시 거는 경우)를 단위 시험에 더했습니다.
- **시험:** 단위 시험 `motor_output_stage`(새로 추가, 24건, `unit` 라벨. Pi4 빠른 시험 `ctest -L unit`이 19개에서 20개로 늘어남)

### 감속 명령 바닥과 200 ERPM 나누기 (2026-11-20, 리팩토링 2순위)

감속 정지에서 `stop_handbrake_below_erpm`(200 ERPM) 하나가 세 가지 일을 했습니다.
1. 감속 명령이 어디까지 내려가 기다리는지(명령 바닥)
2. 측정 속도가 얼마 이하면 감속을 끝내고 정지 출력으로 넘기는지(최근 3개 중 2개)
3. StopOutput이 핸드브레이크를 거는 속도(놓는 기준은 그 2배)

2와 3은 같아야 합니다. 2가 3보다 크면 넘기는 순간 브레이크 20 A가 한 번 튑니다. 그래서 **1만 따로** 떼어 냈습니다. 다음 동작 수정('감속 중 실제 제동')에서 명령 바닥만 낮춰 볼 수 있게 하려는 것입니다.

- **새 설정 `planning.stop_ramp_command_erpm`:**
  - 기본값 0은 '설정 안 함 = 핸드브레이크 진입값과 같게'입니다. 지금 배포 설정에는 넣지 않았으므로 **차 동작은 그대로**입니다.
  - 처음(17fd01f)에는 기본값이 −1이고 0은 거부했습니다. 감속은 `stop_handbrake_below_erpm`이 0이면 넘기는 속도를 200으로 읽는데(핸드브레이크 진입은 0 그대로), 새 설정만 0을 거부해 0을 적으면 제어기가 켜지지 않는 함정이 되어, 11-20 저녁에 0으로 맞췄습니다. 이제 −1 등 음수는 거부합니다. 11-20 21:16 배포(d1bc2aa)부터 Pi4에도 0 규칙이 들어갔습니다.
  - `speed_pid_min_erpm`(VESC `s_pid_min_erpm`, 50) 이상, 진입값 이하만 받습니다.
    - 50보다 낮으면 VESC가 속도 제어를 멈추고 duty 0 제동(몇 A 수준)으로 바뀝니다. 그러면 가파른 내리막에서 0.6초 대기 동안 속도 제어가 하던 30~50 A 제동이 사라집니다(검토 11-20). 명령 바닥 0 ERPM은 구동 명령 0, 곧 정지 출력이 되므로 0은 '설정 안 함'으로 씁니다.
    - 진입값보다 크면 평지에서 측정 속도가 진입값까지 내려오지 못합니다.
  - **바닥을 낮춰 실차에 쓰기 전에:** 바닥이 낮으면 대기 중 속도 제어가 더 세게 제동하고, 그 샘플이 유지 전류 계산에 들어갑니다. 11-14 검토 모델은 '바닥 = 진입값'으로만 확인했으므로, 실차 전에 그 모델을 다시 돌려야 합니다.
- **코드:**
  - `RawTrialController::beginStopRamp(..., end_erpm, command_end_erpm)`: 명령은 `command_end_erpm`까지 내려가 기다리고, 감속 끝 판정은 그대로 `end_erpm`(진입값)입니다. 0.6초 상한도 명령이 바닥에 닿은 때부터 잽니다.
  - `StopOutput::beginStopRamp`: 명령 바닥을 받습니다(감속 샘플을 판정하는 때).
  - `StopRampSummary(command_end, end)`: `wait_s`는 명령 바닥부터, `end_above`는 진입값 기준입니다. 바닥이 진입값보다 낮으면 측정값 판정으로 먼저 끝나는 일이 많아 `wait_s=na`가 정상일 수 있습니다.
- **기록:**
  - `[STOP_RAMP] begin`의 `end_erpm=`은 명령 바닥입니다. 두 값이 다를 때만 `handover_erpm=`을 붙입니다.
  - 시작 줄도 다를 때만 넘기는 속도를 따로 적습니다. 기본값이면 줄이 예전과 같습니다.
- **같은지 확인:**
  - 원래 `raw_trial`(a6572d1)과 새것에 같은 무작위 입력을 넣었습니다. 4,000번 실행해서 감속 시작 20,315번, 감속 중 tick 142,101개, 감속 끝 6,614번을 비교했습니다.
  - 새 설정을 생략해도, 진입값과 같게 줘도 tick마다 출력이 똑같았습니다.
- **시험:**
  - 단위 `raw_commissioning_contract`: 바닥 100(진입 200)일 때 기울기·대기·넘기기, 0.6초 상한이 바닥부터 잼, 잘못된 값 거부
  - 단위 `field_diagnostics`: 요약의 두 기준
  - ROS `planning_stop_ramp_ros`:
    - 'command end' 장면(바닥 100, 진입 200, 1초 감속): 명령이 100~200 사이로 내려감, 브레이크 튐 없음, 감속 시작 줄·시작 줄, 끝 줄의 `wait_s`(바닥부터)와 `end_above`(200 기준)
    - 기본값의 감속 시작 줄과 시작 줄이 예전과 같음
    - 설정 거부(음수, 49, 200 초과, NaN; 처음에는 0도 거부했으나 11-20 저녁부터 0 = 설정 안 함)
- **독립 검토(11-20):** 동작 차이는 없었습니다. 하한을 50으로 올렸고, 바꾼 연결(StopOutput·요약)과 0.6초 상한을 잡는 시험, 시작 줄 시험을 더했고, 주석을 고쳤습니다.

### 1·2순위 뒤 정리 세 가지 (2026-11-20 저녁)

1·2순위를 되짚어 보며 찾은 부담 세 가지를 고쳤습니다. 차 동작은 바뀌지 않습니다.

- **설정 0 규칙:** `planning.stop_ramp_command_erpm`의 '설정 안 함'을 −1에서 **0**으로 바꿨습니다. 감속은 `stop_handbrake_below_erpm`도 0이면 200으로 읽습니다(감속에서만, 핸드브레이크 진입은 0 그대로). 그런데 새 설정만 0을 거부해서, 0을 적으면 제어기가 켜지지 않았습니다. 이제 0은 기본값(넘기는 속도와 같게)이고, 음수, 0보다 크고 `speed_pid_min_erpm`(50)보다 작은 값, 넘기는 속도 초과, NaN, 무한대는 거부합니다. yaml에는 다른 실수 설정처럼 `0.0`으로 적어야 합니다(`0`은 ROS가 정수로 읽어 어느 실수 설정이든 시작을 거부함).
- **감속 ROS 시험 나누기:** 장면 17개를 시험 하나로 돌리니 90초 제한에 약 65초가 걸렸습니다. 이제 `planning_stop_ramp_ros_1`(앞 9장면과 설정 거부 검사)과 `planning_stop_ramp_ros_2`(뒤 8장면, `trace_every_tick`)로 나눴습니다. 각각 약 32초와 35초 걸리고, DDS domain이 달라(227, 228) 동시에 돌 수 있습니다. 팀 GUI 로그 계약 검사(`control_trace`·`vesc_trace`·`link_trace`·`[SLIP]`)는 두 시험이 각자 자기 장면의 줄로 합니다(`[SLIP]` 줄이 반드시 있어야 하는 것은 미끄러짐 표시 장면이 있는 `_2`뿐, `_1`의 언덕 유지·취소 후 평지가 찍는 막힘 줄도 형식 검사). 손으로 돌릴 때는 `controller_ros_tests --stop-ramp-only`(전부), `--stop-ramp-only 1`, `--stop-ramp-only 2`를 씁니다.
- **출력 흐름 설명:** 1순위로 출력 결정이 `motor_output.hpp`와 노드 두 곳에 나뉘었습니다. 그래서 노드의 `releaseMotor` 위와 `motor_output.hpp` 맨 위에 '누가 정하고, 누가 입력을 모으고, 누가 보내고 로그를 찍는지'를 단계별로 적었습니다. 코드는 그대로입니다. 한 tick에 정지 출력이 두 번 이상 불릴 수 있다는 점(멈춤·고장·대기 경로가 따로 부름)도 적었습니다. 감속 중 제동을 넣을 때 호출마다 세는 값을 두면 안 됩니다.
- **확인:** 나누기 전 전체 실행과 두 시험의 검사 이름을 모두 찍어 비교했습니다. 빠진 검사는 없었습니다(양쪽에서 하는 GUI 계약 검사와, 타이밍에 따라 생겼다 없어지는 검사 1개만 다름). 독립 검토에서 `_1`의 `[SLIP]` 줄 형식 검사가 빠진 것과 0 규칙 설명(감속에서만 0 = 200)을 바로잡았습니다. PC 시험 29/29, GCC 11 확인 통과.

## 작업 내역 (2026-11-11 ~ 11-13, BAE)

e173e9f까지는 저장소에서 Pi4 `~/nomad_cpp_ws`로 배포했습니다(실행 파일 sha256 `f03e70a3…`). 그 뒤 Pi4에서 직접 온도 보호(11-12 야지 시험 전)와 정지 출력(11-12 저녁)을 넣어 21:33에 빌드했고(sha256 `c4a86cf9…`, 백업 `log/stop_brake_20261112`, `log/handbrake_20261112`), 그 소스를 아래 11-13 커밋으로 옮겼습니다. 07668df까지는 Pi4 설치본과 동작이 같고 문구·`status_json` 정지 필드·스타일만 다릅니다. 11-13 17:24에 f6a662b와 수동 GUI VESC 점검 수정을 Pi4에 배포했습니다(실행 파일 sha256 `d65b65c9…`, Release 빌드 5분, Pi4 시험 17/18 통과·실패는 의도된 `rpm_running_floor_ros` 2건, 백업 `release_backups/feat_control_f6a662b_pre_20261113_172018`). 11-13 22:52에 472ad91·1afcbb1(감속 정지)을 Pi4에 배포했습니다(실행 파일 sha256 `369e3700…`, Release 빌드 6분 9초·경고 0, 사용자 요청으로 빠른 단위시험 15/15만 실행하고 ROS 시험은 PC에서만 확인, 백업 `release_backups/feat_control_1afcbb1_pre_20261113_224455`; 감속만 끄려면 설치본 `install/nomad_control_cpp/share/nomad_control_cpp/config/planning_headless.yaml`의 `planning.stop_ramp_s`를 0으로, 다시 빌드 불필요). Pi4의 실행 스크립트(`scripts/*.sh`, `desktop/`)는 Pi4 것을 그대로 두었습니다(저장소 판은 경로 일반화판, Pi4 미검증). 11-15 14시 20분쯤 GUI 팀원이 그 Pi4 소스(1afcbb1)에 수동 후진을 넣어 Pi4에서 빌드했습니다(실행 파일 sha256 `915e9894…`, Pi4 빠른 시험 7/7, 드라이버 yaml `speed_min` −800; 그 변경분을 04b3886 위에 얹은 것이 11cfb8b). 11-15 17:01(실제 시각, Pi4 시계는 약 5.6일 늦음)에 1d47cf0을 Pi4에 배포했습니다(실행 파일 sha256 `d2bbe876…`, 시계가 틀려 예전 빌드 폴더를 백업으로 옮기고 새로 Release 빌드 7분 36초·컴파일 경고 0(시계 차이 경고만), Pi4 빠른 단위시험 16/16·후진 시험 94/94, ROS 시험은 PC에서 확인, 백업 `release_backups/feat_control_1d47cf0_pre_20261115_165157`, 드라이버 yaml `speed_min` −800 그대로). 04b3886의 감속 정지 수정(0.6초 대기 등)도 이때 처음 Pi4에 들어갔습니다. 같은 날 18:33에 팀원이 Pi4 src에서 `manual_servo_rate_s`를 1.0으로 바꿨고(빌드 안 함, e076d48로 커밋), 20:32에 e076d48(445cfef 포함)을 배포했습니다(실행 파일 sha256 `68827bc0…`, Pi4 시계가 맞은 상태에서 새로 Release 빌드 6분 57초·경고 0, Pi4 빠른 단위시험 16/16, 백업 `release_backups/feat_control_e076d48_pre_20261115_202341`). 11-16 16:40에 4e64c7e를 배포했습니다(e076d48 + 동작을 바꾸지 않는 리팩토링·설정 범위 오류 문구·컴파일 경고 옵션, 서보 표시는 되돌려 빠짐, 실행 파일 sha256 `92523911…`, 배포 전 Pi4 소스는 e076d48과 같았음, 새로 Release 빌드 7분 7초·경고 0, Pi4 빠른 단위시험 16/16, ROS 시험은 PC에서 확인, 백업 `release_backups/feat_control_4e64c7e_pre_20261116_163143`, 드라이버 yaml `speed_min` −800 그대로). 11-16 22:44에 515c704를 배포했습니다(4e64c7e + 팀 GUI용 VESC 표시 값, 제어 판단은 같음, 실행 파일 sha256 `c515287e…`, 배포 전 Pi4 소스는 4e64c7e와 같았음, 새로 Release 빌드 6분 52초·경고 0, Pi4 빠른 단위시험 17/17(새 `vesc_telemetry_display` 포함), ROS 시험은 PC에서 확인, 백업 `release_backups/feat_control_515c704_pre_20261116_223622`, 드라이버 yaml `speed_min` −800 그대로). 이날 저녁 Pi4는 학교 Wi-Fi에서 `lpp.local` = 192.168.0.10이었습니다. 11-17 13:15에 f6f4946을 배포했습니다(현장 진단 기록·차량 상태 50 Hz·정지 유지 경고, 유지 전류와 멈춤·출발 판단은 같음, 실행 파일 sha256 `53db03f2…`, 배포 전 Pi4 소스는 515c704와 같았음, 새로 Release 빌드 6분 43초·경고 0, Pi4 빠른 단위시험 18/18(새 `field_diagnostics` 포함), ROS 시험 22/22는 PC에서 확인, 백업 `release_backups/feat_control_f6f4946_pre_20261117_130757`, 드라이버 yaml `speed_min` −800 그대로, Pi4 주소 192.168.0.10). 11-17 13:37에 58c83fc를 배포했습니다(명령이 없는 창은 `link_trace`를 매초 찍지 않음, 로그만 바뀜, 실행 파일 sha256 `afde4fa8…`, 배포 전 Pi4 소스는 f6f4946과 같았음, 새로 Release 빌드 6분 44초·경고 0, Pi4 빠른 단위시험 18/18, 백업 `release_backups/feat_control_58c83fc_pre_20261117_133023`). 11-17 16:22에 27890e1을 배포했습니다(2차 묶음: 감속 정지 끝 3샘플, 끊김 뒤 재출발 0.3초 대기, 미끄러짐·막힘 표시, 출력 경로 시험, 실행 파일 sha256 `9f5e479e…`, 배포 전 Pi4 소스는 58c83fc와 같았음, 새로 Release 빌드 7분 20초·경고 1(StopRamp 초기화 목록, 동작 무관, f7d4382에서 고침), Pi4 빠른 단위시험 19/19(새 `slip_monitor` 포함), ROS 시험 23/23은 PC에서 확인, 백업 `release_backups/feat_control_27890e1_pre_20261117_161506`). 11-19 10:30에 f5caad8을 배포했습니다(감속 정지 끝 '최근 3개 중 2개' + f7d4382 경고 수정, 실행 파일 sha256 `c55f03b8…`, 배포 전 Pi4 소스는 27890e1과 같았음, 새로 Release 빌드 7분 25초·경고 0, Pi4 빠른 단위시험 19/19, ROS 시험은 PC에서 확인, 백업 `release_backups/feat_control_f5caad8_pre_20261119_102208`). 11-19 19:43에 4b8af61을 배포했습니다(1·2·3·4·6순위: GUI가 읽는 로그 줄이기 b2d006a, 배포 설정·팀 GUI 계약 시험과 `[CONFIG]` 경고 a3f6daf, 통신 상태 `LinkMonitor` a9598e1, `publishStatus` 나누기와 1초 로그 줄 단조 시계 64505f5, 시험 라벨 4b8af61. 실행 파일 sha256 `11519bd9…`, 배포 전 Pi4 소스·설치본 설정은 f5caad8과 같았음, Pi4는 켠 직후 시계가 11-09로 늦었다가 1분 안에 NTP로 맞춰진 뒤 진행, 새로 Release 빌드 7분 24초·경고 0, Pi4 빠른 시험 `ctest -L unit` 19/19, ROS 시험 27/27과 GCC 11 확인은 PC에서, 백업 `release_backups/feat_control_4b8af61_pre_20261119_193549`, 드라이버 yaml `speed_min` −800 그대로). 11-20 16:17에 6ab4442를 배포했습니다(11-19 저녁 주행 분석 반영: 감속 시작을 최근 측정값 3개로, 끊김 뒤에는 플래너 STOP이 재출발 대기를 지우지 않음, `[LPP_LOST]`·`[LPP_BACK]` 줄. 실행 파일 sha256 `dab56b51…`, 배포 전 Pi4 소스·설치본 설정은 4b8af61과 같았음. Pi4 시계가 10-12로 39일 늦고 동기화되지 않은 상태였습니다(Pi4는 chrony로 Pi5를 따르고, GUI가 연결할 때 그날의 Pi5 주소를 받음). 그래서 예전 빌드 폴더를 백업으로 옮기고 새로 Release 빌드 7분 46초·컴파일 경고 0(시계 차이 경고만), Pi4 빠른 시험 `ctest -L unit` 19/19, ROS 시험 27/27과 GCC 11 확인은 PC에서, 백업 `release_backups/feat_control_6ab4442_pre_20261120_160755`, 드라이버 yaml `speed_min` −800 그대로). 11-20 20:18에 17fd01f를 배포했습니다(차 동작을 바꾸지 않는 리팩토링 두 개: 출력 단계 `MotorOutputStage` a6572d1, 감속 명령 바닥 설정 `planning.stop_ramp_command_erpm` 17fd01f, 어느 설치본 yaml에도 넣지 않아 기본값 200 그대로. 실행 파일 sha256 `7ea89004…`, 배포 전 Pi4 소스·설치본 설정은 6ab4442와 같았음, Pi4 시계가 다시 10-12로 동기화되지 않아 예전 빌드 폴더를 백업으로 옮기고 새로 Release 빌드 7분 27초·컴파일 경고 0(시계 차이 경고만), Pi4 빠른 시험 `ctest -L unit` 20/20(새 `motor_output_stage` 포함), ROS 시험 28/28과 GCC 11 확인은 PC에서, 백업 `release_backups/feat_control_17fd01f_pre_20261120_200950`, 드라이버 yaml `speed_min` −800 그대로). 11-20 21:16에 d1bc2aa를 배포했습니다(1·2순위 뒤 정리: 감속 명령 바닥 설정의 '설정 안 함'을 0.0으로, 감속 ROS 시험 나누기(PC 전용), 출력 흐름 주석. 차 동작 같음, 실행 파일 sha256 `4e09619b…`, 배포 전 Pi4 소스·설치본 설정·드라이버 yaml은 17fd01f와 같았음, Pi4 시계가 10-12로 동기화되지 않아 예전 빌드 폴더를 백업으로 옮기고 새로 Release 빌드 7분 33초·컴파일 경고 0(시계 차이 경고만), Pi4 빠른 시험 `ctest -L unit` 20/20, ROS 시험 29/29와 GCC 11 확인은 PC에서, 백업 `release_backups/feat_control_d1bc2aa_pre_20261120_210826`). 11-25 12:11에 a4ef992를 배포했습니다(`[LPP_LOST]` 기록을 `linkLost()` 하나로 합친 리팩토링, 줄 내용과 차 동작 같음. 실행 파일 sha256 `fe153ab4…`, 배포 전 Pi4 소스·설치본(`4e09619b…`)·드라이버 yaml은 d1bc2aa와 같았음, Pi4 시계는 맞았지만 예전 빌드 폴더를 백업으로 옮기고 새로 Release 빌드 7분 28초·컴파일 경고 0, Pi4 빠른 시험 `ctest -L unit` 20/20, 처음으로 Pi4에서 ROS 시험 `ctest -L ros` 6/6(약 193초), 백업 `release_backups/feat_control_a4ef992_pre_20261125_115956`). 배포 전에는 Pi4 소스를 가져와 마지막 배포 커밋과 비교하세요(Pi4 시계가 며칠씩 틀려 파일 시각은 믿을 수 없음).

| 커밋 | 내용 |
|---|---|
| 4a16650 | headless 플래닝은 commission 모드에서만 허용(다른 모드에서 null 역참조로 죽던 조합 차단) |
| e48d541 | 안전 상수를 `control_limits.hpp`로, LPP guard가 `motor_max_erpm`을 따름 |
| 2cd3580 | 정지 경로를 `stopAndRelease()` 하나로 |
| 2b7b5a5 | 제어 노드를 라이브러리로 한 번만 컴파일 |
| 1ef60a2 | 손댄 `.cpp`에 `using namespace std` |
| 3dbbba3 | LPP 출력 소유를 `PlanningSupervisor` 상태머신으로 |
| 9ffea82 | 시험 include 정리 |
| ea5e603 | 상태값 이상 사유 분리, 치명 고장만 잠금 |
| 95bc3e2 | 리뷰 수정(시계 역행·드라이버 준비·Idle 중 치명 고장·피크 즉시 해제) |
| cc4ef3e | 모터 55 A / 입력 30 A 분리, 즉시 잠금 60 A |
| e173e9f | ROS 시험 기대값을 현재 정책에 맞춤, 시험 제한시간 150초 |
| 8d5a409 | VESC HFI 설정 파일과 정리 문서 |
| 2da7b01 | (11-13) ESC MOSFET 온도 보호(65 경고 / 80 정지 / 70 미만 재출발) |
| 07668df | (11-13) 정지 출력: 브레이크 20 A → 200 ERPM 이하 핸드브레이크 15 A, `status_json` 정지 필드, 웹 GUI 안내 |
| 74059b1 | (11-13) 문서·안내서 갱신, VESC 드라이버 패치·설정 기록 |
| 7a12ec0 | (11-13) 정지 출력 1단계: `StopOutput` 정책(단위시험), 핸드브레이크 유지 고정·포기 조건, VESC 고장 코드 0 A, 정지 상태 표시(`stop_output`·`erpm_valid` 등), 핸드브레이크 구독자 없음 대기 사유, 실제 설정 자율주행 ROS 시험 |
| 0e9fed4 | (11-13) 재출발 기록 `[RESTART_TRACE]`(`restart_trace_s`), VESC 속도 PID 조정 시험 절차, 출발 보조 검토 결과 |
| 5124b81 | (11-13) 정지 출력 3단계: 핸드브레이크 유지 전류를 정지 직전 안정 주행의 `avg_iq`(구동 부하)에 맞춤(12.5~30 A, 안정 주행이 아니면 약 24 cm 이내 제자리면 직전 값 이상·아니면 30 A, `stop_hold_basis`, 상태값·파라미터 이름은 `load`), VESC Tool 측정(14°·20°에서 30 A로 정지) 기록 |
| 1a2cc4f | (11-13) VESC 속도 PID `s_pid_ki` 0.04 적용과 11-13 VESC 전류 한계(±50 A·배터리 30 A·회생 −30 A) 기록(문서만) |
| f6a662b | (11-13) 지금 VESC 설정 `mcconf_20261113_PID.xml` 추가 |
| 66a4ebb | (11-13) 수동 GUI VESC 점검 기대값을 11-13 VESC 설정에 맞춤, Pi4 배포(`d65b65c9…`) 기록 |
| b917e79 | (11-13) VESC `s_pid_kp` 0.010과 설정 파일 `mcconf_20261113_PID_kp010.xml`, kp 비교·실차 평지 결과(30 A 유지와 모터 발열) 기록 |
| 472ad91 | (11-13) 유지 전류 판정에서 가속 전류 제외: 속도 일정 샘플과 하한 샘플(경사·장애물에 걸려 느려지는 중)만 부하 근거, 끝 0.1초·간격 흔들림 처리, 짧은 기어가기 기준, 끝에서 부하 증가 시 보수적. 실제 평지 71정지 평균 22.8 → 18.1 A |
| 1afcbb1 | (11-13) 감속 정지: LPP STOP·명령 끊김만 0.3초 동안 200 ERPM까지 속도를 줄이고 측정 속도가 200 이하가 되면(최대 0.3초 더, 다음 커밋에서 0.6초) 핸드브레이크(`planning.stop_ramp_s`, `[STOP_RAMP]` 기록), 고장·운영자 STOP·과속은 즉시, 감속 중 새 이동 명령이면 취소, 유지 전류는 감속 시작 기준(감속 중 경사·내리막 신호는 올리기만) |
| 04b3886 | (11-14) 2차 리뷰 반영: 200 ERPM 유지 최대 0.6초(가파른 내리막에서 브레이크 20 A로 넘기지 않게), 명령이 200에 닿을 때 감속 샘플을 앞 구간으로도 판정(근거 2개 이상일 때만, 내리막 경계 사각지대 12~20°에서 2.3~3.8 cm로 예전보다 좁게), 시험 보강(대기 시간·취소 뒤 새 기록), 로그 순서 문서, 472ad91·1afcbb1 Pi4 배포 기록(`369e3700…`) |
| 11cfb8b | (11-15) 팀원이 Pi4에서 직접 넣은 GUI 수동 후진을 그대로 옮김(`manual_reverse_max_erpm` 800, 드라이버 `speed_min` −800, `test_manual_reverse.cpp`). 측정 속도만으로 방향 전환을 판단하는 문제가 있음 |
| ba0d3e5 | (11-15) 방향 전환은 운영자가 반대 방향을 눌렀을 때만(최대 0.5초 대기), 같은 방향 명령은 뒤로 밀림·속도 튐과 상관없이 계속 구동, `status_json` `manual_reversal_wait`, 시험 보강(밀림·튐·대기 상한·MOTOR 시험, 바퀴 걸림 감시 켬), 문서 |
| 1d47cf0 | (11-15) 2차 리뷰 반영: 브레이크가 지면(옛 방향 속도가 최저값보다 100 ERPM 넘게 오름) 대기를 바로 끝냄, `[REVERSAL]` 로그, 시험 보강(멈춘 바퀴 반전·후진 바퀴 걸림·STOP·새 세션·−800 경계·대기 상한 한 틱, ROS 시험 `runManualReverse`: 후진 명령 발행·상태 필드·반전 대기), `commissioning.yaml` 주석, 출처·문구 정정 |
| feb3dd3 | (11-15) 1d47cf0 Pi4 배포 기록(`d2bbe876…`) |
| 445cfef | (11-15) 수동 조종에도 ESC 80 ℃ 정지(세션 종료, 70 ℃ 미만까지 START 거부), RESET 때 과전류 피크 기록 초기화(RESET 직후 피크 한 번에 다시 잠기던 것). |
| e076d48 | (11-15) 팀원이 Pi4에서 바꾼 수동(=LPP) 서보 변화율 0.40 → 1.0/s(끝에서 끝 0.5초, 팀 합의)를 그대로 옮김 |
| 7629970 | (11-15) e076d48 Pi4 배포 기록(`68827bc0…`) |
| ecffb52 | (11-15) 리팩토링: 주행 상태 초기화를 `clearDriveState()`·`beginRunning()` 한 곳으로(`start`·`resumePlanning`·`stop`에 복사돼 있던 것) |
| e1efe81 | (11-15) 리팩토링: `raw_trial` `tick()`을 `tickStopRamp()`·`updateReversalWait()`·`rampMotorCommand()`로 나눔(순서 그대로) |
| acf3b15 | (11-15) 리팩토링: `controlTick()`에서 상태 발행을 `publishStatus()`로 옮김. 플래닝을 끈 빌드가 `[REVERSAL]` 변수 때문에 컴파일 안 되던 것 수정 |
| 7cd79ba | (11-15) 리팩토링: 감속 정지 끝 속도를 노드가 `raw_trial`과 `StopOutput`에 같은 값으로 넘김(경사 작업에서 한쪽만 바뀌어 내리막 판정이 꺼지는 일 방지) |
| 398c9a8 | (11-15) 설정 범위 오류에 값 이름 표시(예: `commissioning.manual_servo_rate_s=1.5 outside 0 < x <= 1`). 검사 조건은 그대로, 시험 없던 범위 9개 추가 |
| 5e59e26 | (11-15) 리팩토링 기록, ROS 시험 'stale telemetry' 대기 0.4 → 0.6초(부하 때 한 번 실패) |
| c74bad9 | (11-15) `test_rpm_floor_ros.cpp`에서 제어기에 없던 100 ERPM 데드존 검사 2개와 그 설정을 뺌(사용자 결정). 나머지 검사(STOP·과속·만료 때 해제 등)는 그대로, 이제 통과 |
| 22760dc | (11-16) 리팩토링: 'headless 자율주행은 대기, 나머지는 잠금' 규칙을 `pauseOrLatch()` 하나로(6곳·3가지 모양이던 것), 제어 주기 지연 검사도 `timerStalled()` 하나로 |
| 230259c | (11-16) 컴파일 경고 `-Wall -Wextra` 켬(제어 코드·ROS 빌드 경고 0), 시험 경고 3곳 정리, 시험에 남은 없는 설정 `planning.startup_boost_enabled` 삭제 |
| 4e64c7e | (11-16) 4d48523 서보(조향) 표시를 사용자 결정으로 되돌림: `status_json`의 `servo_moving`·`steering_estimate_deg`·`steering_target_estimate_deg`, `control_trace`의 서보 값, 웹 GUI 조향 게이지, 미리보기 서보 왕복, `PlanningCalibration::radFor()`와 그 시험을 모두 뺌(코드는 230259c와 같음) |
| 8d90802 | (11-16) 4e64c7e Pi4 배포 기록(`92523911…`) |
| 515c704 | (11-16) 팀 GUI용 VESC 값: `status_json`에 입력 전류·전력·iq·id·duty·vd/vq·MOSFET 3개·Ah/Wh·타코·VESC ID·고장 이름·상태값 나이·추정 속도, 자율주행용 1초 `vesc_trace` 로그 줄, 시험 `vesc_telemetry_display`와 ROS 시험 검사. 표시 전용(제어 판단 바뀜 없음) |
| 5a457c2 | (11-16) 515c704 Pi4 배포 기록(`c515287e…`) |
| f6f4946 | (11-17) 현장 진단:
  - `link_trace` 로그와 `link_*`·`control_tick_max_ms` 상태 키(명령 간격·지연·만료·제어 주기)
  - `vehicle_state` 50 Hz
  - 정지 유지 발열 추정·`[HOLD_LONG]` 경고·`vesc_trace hold_s`(전류는 그대로)
  - 조향 범위 서비스의 음수 시각 종료 수정(`wire_stamp.hpp`)
  - 시험 `field_diagnostics`와 ROS 검사

  독립 검토 4건 반영: 시각 계산은 예전대로, QoS는 reliable 유지, 로그 줄 빈도 제한, 시험 null 처리 |
| 03c3233 | (11-17) f6f4946 Pi4 배포 기록(`53db03f2…`) |
| 58c83fc | (11-17) 명령이 아예 없는 1초 창은 `link_trace`를 매초 찍지 않음(플래너가 꺼져 대기할 때 GUI 로그 읽기 1 KiB/s 초과 방지). 로그만 바뀜 |
| 598863a | (11-17) 58c83fc Pi4 배포 기록(`afde4fa8…`) |
| 27890e1 | (11-17) 2차 묶음: 감속 정지 끝 3샘플 판정, 끊김 뒤 재출발 대기 0.3초, 미끄러짐·막힘 표시(`slip_monitor.hpp`, 표시 전용), 출력 경로 시험. 독립 검토 반영 |
| f7d4382 | (11-17) StopRamp 초기화 목록 경고 수정(동작 같음, 11-19 f5caad8 배포로 Pi4 반영) |
| 69ab7fd | (11-17) 27890e1 Pi4 배포 기록(`9f5e479e…`) |
| f5caad8 | (11-19) 감속 정지 끝 판정을 '연속 3개'에서 '최근 3개 중 2개'로(11-18 지하주차장에서 200 근처 오르내림으로 정지가 중앙값 0.63초, 2번은 상한까지). ROS 'link resume' STOP 확인을 상태값 대기로 |
| 5c0cbf4 | (11-19) f5caad8 Pi4 배포 기록(`c55f03b8…`) |
| b2d006a | (11-19) GUI가 읽는 로그 줄이기: 재출발·감속 정지 매 주기 줄을 끝 요약 줄로(`trace_summary.hpp`, `trace_every_tick` 기본 꺼짐), `[STOP_RAMP] end`를 주기 맨 끝에, 그 주기 `[PLANNING_WAIT]` 생략, 대기 줄은 바뀔 때·10초마다, 종료 때 끝 줄. 로그만 바뀜(11-19 19:43 4b8af61 배포로 Pi4 반영) |
| a3f6daf | (11-19) 배포 설정 시험(yaml 4개를 Pi4 순서로, 드라이버 토픽·조향 범위, 상태값의 배포 값), 팀 GUI 계약 시험(로그 줄 4종, HTTP 상태 키 68개, 키보드 시간 값), 시작 때 `[CONFIG]` 쓰이지 않는 설정 이름 경고, 가끔 실패하던 stale IMU·기울기 시험을 상태값 대기로. 차 동작은 같음 |
| a9598e1 | (11-19) 리팩토링: LPP 통신 상태(1초 창, 끊김 뒤 재출발 대기, `link_trace` 규칙)를 `link_monitor.hpp` `LinkMonitor` 하나로. 재출발 대기 단위 시험. 동작·로그·상태값 같음 |
| 64505f5 | (11-19) 리팩토링: `publishStatus`를 역할별 함수로(실제 노드 비교로 상태값·텍스트 줄 같음 확인). `control_trace`·`vesc_trace` 1초 간격을 단조 시계로(시계를 뒤로 맞추면 두 줄이 멈추던 문제) |
| 4b8af61 | (11-19) 시험 정리: `unit`·`ros`·`script` 라벨(Pi4 빠른 시험 `ctest -L unit`), 손으로만 돌리던 Python 시험 3개를 ctest에 등록, GCC 11 경고 확인 스크립트(`test/gcc11_check.sh`, 경고 0) |
| 635c31d | (11-19) 4b8af61 Pi4 배포 기록(`11519bd9…`) |
| 6ab4442 | (11-20) 11-19 저녁 주행 분석 반영: 감속 시작을 최근 측정값 3개로(HFI 한 번 낮은 값에 30 A 바로 정지 2/88), 끊김 뒤에는 플래너 STOP이 재출발 대기를 지우지 않음, 끊김마다 `[LPP_LOST]`·`[LPP_BACK]` 줄과 감속 취소 줄 `cmd_age_ms`. 독립 검토 반영(11-20 16:17 Pi4 배포) |
| 04031bb | (11-20) 6ab4442 Pi4 배포 기록(`dab56b51…`) |
| a6572d1 | (11-20) 리팩토링 5b: 출력 단계를 `motor_output.hpp` `MotorOutputStage`로(무작위 211만 건 비교에서 차이 0, 단위 시험 `motor_output_stage`). 차 동작 같음(11-20 20:18 Pi4 배포) |
| 17fd01f | (11-20) 리팩토링 2순위: 감속 명령 바닥(`planning.stop_ramp_command_erpm`, 기본 −1 = 진입값)을 감속 끝·핸드브레이크 진입(200 ERPM)과 분리. 기본값에서 차 동작 같음(무작위 비교 차이 0)(11-20 20:18 Pi4 배포) |
| 535eb2e | (11-20) 17fd01f Pi4 배포 기록(`7ea89004…`) |
| d1bc2aa | (11-20) 1·2순위 뒤 정리: 감속 명령 바닥 설정의 '설정 안 함'을 0으로(−1 거부), 감속 ROS 시험을 `planning_stop_ramp_ros_1`·`_2`로 나눔(각 약 32·35초), 출력 흐름 설명 주석. 차 동작 같음(11-20 21:16 Pi4 배포) |
| 2a6e027 | (11-20) d1bc2aa Pi4 배포 기록(`4e09619b…`) |
| a4ef992 | (11-20) 리팩토링 3순위 일부: `[LPP_LOST]`를 쓰는 두 곳(명령 받기, 20 ms 처리)을 `linkLost()` 하나로. 줄 내용과 차 동작 같음. 3순위의 나머지(`setupPlanning`·`tickPlanning` 나누기)는 11-27 시연 뒤로 미룸(11-25 12:11 Pi4 배포) |
| 6af7b5b | (11-25) a4ef992 Pi4 배포 기록(`fe153ab4…`, Pi4 단위 20/20·ROS 6/6) |
| e6a0863 | (11-25) 11-22 VESC 설정 `mcconf_20261122_FINAL.xml`·`acconf_20261122_FINAL.xml` 기록(배터리 4셀·차단 13.6/12.8 V, ERPM ±3000, Timeout Brake 0 A 유지), `current_a`·`iq_a` 설명. 문서·설정 파일만, 제어기 코드·설정 같음(Pi4 배포 불필요) |
| 734ab8e | (12-03) 시험·문서 정리: 수동으로만 돌던 ROS 시험 `--running-floor-only`(1000 ERPM 바닥, 자율·수동)와 `--headless-resume-only`(STOP 뒤 자동 재출발)를 ctest `running_floor_ros`·`headless_resume_ros`(`ros` 라벨)로 등록, `LPP_HEADLESS.ko.txt`를 현재 코드·yaml로 정정(설정 4개 순서, 조향 ±0.6109 rad, 최소 1000 ERPM, 비치명 정지는 RESET 없이 재출발), `VehicleState.speed_valid`에 핸드브레이크 유지 중 false 조건 추가(`stop_output_.erpmValid()`, 지금은 `planning.calibration_verified=false`라 늘 false로 같음). 모터 출력·정지 판단은 같음. Windows PC라 빌드·시험은 돌리지 못함(Pi4 배포 전 `ctest -L ros`로 확인 필요) |
| 3ffbebd | (12-03) 설정 검증과 작은 정리(2순위): 배포값과 코드 기본값이 다른 설정(정지 브레이크·핸드브레이크·최소 핸드브레이크 전류, headless일 때 `planning.erpm_per_mps`·`minimum_running_erpm`·`feedback_limit_erpm`·`stop_ramp_s`)이 params 파일에 없으면 `[CONFIG_DEFAULT]` 경고(동작은 같음), `planning.feedback_limit_erpm + commissioning.stationary_erpm >= commissioning.overspeed_erpm`이면 시작 거부(과속 감속보다 과속 잠금이 먼저 걸리는 설정; 배포 1200+50 < 2500), 미끄러짐 판정이 `3721.88` 대신 `planning.erpm_per_mps`를 씀(표시 전용, 배포값 같음), `RawOptions::motor_max_erpm` 기본값을 `limits::kMotorMaxErpm`으로(값 1850 같음), 웹 GUI Space 정지가 글자 입력칸(관찰 메모)에서는 띄어쓰기(Escape는 그대로 정지), `cli_reject_*`를 `WILL_FAIL` 대신 오류 문구로 판정, `-Wpedantic`을 11-16 뒤 추가된 시험 12개에도, `Build-Release.ps1`에 빠진 `launch/`·`AUTONOMY_GUIDE.ko.txt`·스크립트 4개, `linux/connection.local.conf`를 .gitignore와 데스크톱 zip에서 제외. 모터 출력·정지 판단은 같음. Windows PC에서 ROS 없는 단위 시험(g++ `-Wpedantic` 경고 0)·브라우저 계약 시험은 통과, `controller_node.cpp`·ROS 시험은 빌드하지 못함(Pi4 배포 전 `ctest -L ros` 필요) |
| 5b05b99 | (12-03) ctest `headless_resume_ros`의 `ROS_DOMAIN_ID`를 233→225로(Fast DDS는 232까지라 시작하자마자 실패, 734ab8e에서 잘못 넣음). WSL Debian + RoboStack ROS 2 Humble(GCC 15)에서 3ffbebd+이 수정으로 `colcon build` 경고 0, ctest 31개(unit 20·ros 8·script 3) 모두 통과. `gui_manual_browser_contract`는 그 환경에 node가 없어 등록되지 않음(Windows에서 통과). Pi4(GCC 11) 빌드와 실차는 미확인 |
| 2cc1c18 | (12-04) `cli_reject_nonfinite_exit`·`cli_reject_text_exit`(WILL_FAIL) 추가: 3ffbebd의 `PASS_REGULAR_EXPRESSION`은 종료 코드를 보지 않아, 오류 문구를 찍고 0으로 끝나도 통과했음. 확인 환경 Ubuntu 22.04 + apt ROS 2 Humble + GCC 11.4(WSL, Pi4와 같은 OS·컴파일러, 아키텍처만 x86_64): `colcon build` 경고 0, ctest 전부 통과. WSL에서 `systemd-timesyncd`가 약 32초마다 시계를 0.55초 되돌려 ROS 시험이 정지 판정으로 실패하므로, 그 환경에서는 timesyncd를 끄고 돌림. `--measured-speed-only`는 e6a0863과 이 커밋 모두 평시 20회·CPU 부하 20회 실패 0. 실차는 미확인 |
| 3552caa | (12-04) 734ab8e의 `speed_valid` 핸드브레이크 조건을 되돌림: 핸드브레이크 유지 중에도 `VehicleState.speed_valid`는 다른 조건대로(속도 0). dev·feat/percep 등의 Python `planning_command`(command_selector.py)는 `speed_valid`를 우회 없이 필수로 보므로, `calibration_verified=true`로 바꾼 뒤 함께 쓰면 "정지 명령만 옴 ↔ 유효 명령이 와야 핸드브레이크 해제"로 재출발이 막힘. 지금 배포 설정은 `calibration_verified: false`라 이 커밋 전후 발행값이 같음(늘 false). ERPM 측정 가능 여부는 `status_json`의 `erpm_valid`. 또 `linux_launcher_contract`는 `linux/`가 있을 때만 등록(Build-Release.ps1의 Pi용 소스 묶음에는 `linux/`가 없어 전체 ctest에서 실패했음) |
| bc88c19 | (12-04) 상수 정리(값·동작 같음): 제어 주기 20 ms를 `limits::kControlTick`·`kControlTickS`로 모아 타이머, 종료 시 정지 출력 대기, 속도 피드백 첫 tick dt에서 사용. ESC 과열 사유·로그 문구 7곳에 글자로 박혀 있던 80/70/65 ℃를 `ThermalConfig`(stop_c·resume_c·warn_c)에서 만들도록 바꿈. 바뀐 문구 7개가 이전 문구와 글자까지 같음을 따로 검사함 |
| 3d33c3d | (12-04) 시험 안전망(동작 같음): ROS 없는 단위 시험 10개가 따로 두던 카운팅 검사 도우미를 `test/test_support.hpp` 하나로 모음(실패 문구·종료 코드 같음; 예외로 멈추는 시험 4개, 실패 문구가 다른 3개, ROS 시험은 그대로). 팀 GUI가 읽는 `control_trace`·`vesc_trace`·`[STOP_RAMP] begin`·`[STOP_RAMP] end` 줄의 문구를 ROS 없는 `log_lines.hpp`로 옮기고(출력 글자 같음) 새 단위 시험 `log_line_text`로 글자 그대로 고정. GCC 11 경고 0, ctest 34개 통과 |
| ce96c74 | (12-04) 작은 추출(동작 같음): GUI 수동 세션 방어(세션 ID 형식, 끝난 ID 4096개 기억, 명령 stamp 신선도, UPDATE 순번, 자율 승인 세션의 운용자 heartbeat)를 ROS 없는 `ManualSessionGuard`(`manual_session_guard.hpp`)로, VESC 드라이버 graph 검사(토픽별 publisher/subscriber 수, 경쟁 판정, 대기 사유, 50Hz 제어 중 0.1 s 결과 재사용·START 때 새 검사)를 `DriverGraph`(`driver_graph.hpp`)로 옮기고, 8곳의 `planning_headless_ && planning_resume_after_stop_` 조건을 `autoResumeProfile()` 하나로 모음(판단 순서·로그·응답 문구 같음). 새 단위 시험 `manual_session_guard`·`driver_graph_check`. GCC 11 경고 0, ctest 36개 통과 |
| f59a8a0 | (12-04) `NOMAD_ENABLE_PLANNING` 빌드 스위치 정리(C7, 동작 같음): 어디서도 빌드하지 않는 OFF 쪽 `#ifdef`/`#else` 블록을 `controller_node.cpp`·`test_controller_ros.cpp`에서 지우고 CMake에서 계획 인터페이스와 계획 ROS 시험을 늘 빌드함. 배포 스크립트·안내서의 `-DNOMAD_ENABLE_PLANNING=ON`은 그대로 받고 OFF면 CMake가 멈춤. GCC 11 경고 0, ctest 36개 통과 |
| feeacab | (12-04) 긴 계획 함수 나누기(C1, 동작 같음): `setupPlanning()`의 `planning.*` 읽기·검사를 ROS 없는 `PlanningConfig`(`planning_config.hpp`의 `loadPlanningConfig`)로 옮기고(선언 순서·기본값·거부 문구·`[STOP_RAMP]` 시작 줄의 자리 같음), 20 ms마다 도는 `tickPlanning()`을 단계별 함수 5개(`tickPlanningSafety`·`tickPlanningResume`·`tickPlanningStart`·`tickPlanningSpeed`·`tickPlanningOutput`)로 나눔(문장·순서·조기 종료 같음). 새 단위 시험 `planning_config_check`(기본값, 배포 설정 4개 값, 거부 문구 13가지와 먼저 걸리는 순서). GCC 11 경고 0, ctest 37개 통과 |
| 744f9f4 | (12-04) 정지 출력 헤더 나누기(S5, 동작 같음): `stop_output.hpp`의 부하 추정(주행 표본, 정착·사용 가능 판정, 감속 정지 표본, 유지 전류 크기와 근거)을 `stop_load_estimator.hpp`의 `StopLoadEstimator`로 옮기고, `StopOutput`은 0 A·브레이크·핸드브레이크 선택과 유지 고정·포기만 맡음(공개 함수와 출력 값은 그대로). 새 단위시험 `stop_load_estimator` 추가. GCC 11 경고 0, ctest 38개 통과 |
| 98a82d7 | (12-04) 문서 정리(코드 변경 없음): README의 커밋·배포 기록 표, 11-11~11-13 배포 기록, 11-19~11-20 리팩토링 기록 5절을 이 파일(`HISTORY.ko.md`)로 그대로 옮기고, README의 시험 개수·드라이버 핸드브레이크 상한과 설치 안내서(`GUIDE`·`ROS_TRIAL_GUIDE`·`RAW_COMMISSION_GUIDE`·`STABILITY_GUIDE`·`STEERING_CALIBRATION`·`AUTONOMY_GUIDE`)와 `LPP_HEADLESS`·`PI_UPDATE`의 오래된 값(오프라인 시험 수, `-DNOMAD_ENABLE_PLANNING`, 정지 전류, 서보 범위·변화율, 제어 주기 등)을 현재 코드·yaml에 맞게 날짜를 붙여 정정. GCC 11 경고 0, ctest 38개 통과 |
| (이 커밋) | (12-04) 문서 정리 검토 반영(코드 변경 없음): `RAW_COMMISSION_GUIDE`의 서보 0~1 정정에서 근거 없는 '11-07부터'를 빼고 11-08 기록에 이미 0~1이었다고 고침. 전류 기준 정정은 55A·30A를 넘으면 바로 출력 해제, 0.3초 지속·60A 초과 1회·10초 3회 피크면 잠금으로 고침. GCC 11 경고 0, ctest 38개 통과 |

통합 GUI(`feat/gui` ddfb8c3, a1c24af): 플래닝 창 '제어기 복구' 버튼, 복구 결과 전용 표시, 복구 중 창 닫기 보호.
