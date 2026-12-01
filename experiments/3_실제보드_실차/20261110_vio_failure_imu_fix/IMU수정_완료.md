# IMU 100Hz·지연·제어 자동복구 — 2026-11-10

상태: 승인한 수정과 Pi5·Pi4·Jetson native 빌드·설치 완료. 관련 단위/격리 검사는 통과했다. **실행 중 모듈 재시작·센서 기동·리셋·모터 명령은 하지 않았다. 사용자가 GUI를 다시 실행해 시험 시작/플래너 연결할 때 적용한다.** 실제 센서 ODR·VIO 장시간 안정성·차량 자동복귀는 다음 실물 시험에서 확인해야 한다.

## 승인 범위

사용자에게 IMU100Hz/역순가드, 시작 전 시각 정합, 최신 상태·지도 처리와 유효기간 정합, 일시 입력 단절 후 제어 자동복귀의 네 단계를 제시했고 ‘해볼래?’로 실행을 승인받았다. GUI 기록 시작 오류(vio_compare KeyError) 추가 수정을 별도로 질문했으며 사용자는 ‘현재 승인한 범위만 완료’를 선택했다. 따라서 그 기록 초기 상태 오류는 이번에 수정하지 않았다. 후속 기록 열기 기본 위치 질문은 기존 승인된 공유 주행기록 경로 연결을 재확인했다.

## Jetson — IMU 발행과 인지 상태

- 기존 native ROS Humble(rclcpp16.0.7)/DepthAI2.29.0 사용. 새 SDK 다운로드 없음.
- `nomad_oak_cpp` 기본값과 `/home/nvidia/nomad_ws/config/oak_cpp.yaml`의 `imu_rate_hz`200→100. SDK gyro/accel 요청과 최종 출력 목표를100Hz로 맞췄다. 실제 장치 ODR은 미측정이며 시작 로그에서 raw unique gyro Hz/출력 Hz를 구분한다.
- gyro 원래 capture 시각을 보존한다. 반복·역순 센서 보고는 제외하고 gyro 양쪽의 실제 accel 표본으로만 보간한다. bracket최대30ms/각큐64개, 긴 결손 외삽 금지.125Hz 등 SDK 반올림과100Hz 근처 시각 흔들림에도 출력 목표 주기를 유지하도록 예약 위상 기반 선별을 사용한다.
- 기존 시작 시 고정 steady→Unix 매핑은 이미 올바른 방식이라 유지했다. 실행 중 wall clock을 raw capture에 덮어쓰지 않는다. capture/전송 시각·전송 전 나이·gyro/accel 차이·wall-fixed 차이·원시/출력Hz·제외 수를5초 주기로 기록한다.
- mapper `/nomad/perception/status`는 원래 상태 발행시각과 센서/지도 capture 신선도 검사가 분리돼 있었다. 그 조건은 유지하고 lease0.3→1.0초/전송QoS최신1개로 변경했다. 기존 메시지 유효기간 상한1초를 넘기는1.5초안은 적용하지 않았다. 원시 데이터 없이 READY를 만들어내지 않는다.
- OAK설치 `/home/nvidia/nomad_ws/install/nomad_oak_cpp/lib/nomad_oak_cpp/oak_publisher`. workspace소스와 기존 `tools/oak_depth_switch_20261110/nomad_oak_cpp` 빌드 사본을 함께 수정했다.
- mapper는 `traversability/install`, `runtime`, `runtime-semantic-test`에 원자 설치했다. GUI runtime-map-preview의 기존 symlink를 보존했다. 필수 manifest의 변경 binary/source 항목만 갱신해 기존 실제 runtime 검사가 새 바이너리를 읽도록 했다.
- OAK·mapper native 빌드·설치exit0. 최종 native `oak_imu_sync`1/1 PASS. 초기구형CTest의--test-dir미지원/No tests found는 PASS로 계상하지 않았고 실제build디렉터리에서 다시 실행했다.
- 백업 `/home/nvidia/nomad_ws/log/imu100_status_20261110_163455/board_before.tgz`. 실제 명령 `jetson/deploy_native.sh`, `jetson/refine_native.sh`; 결과 `jetson/results/native_deploy.json`, `final_native.json`, `receipt.json`; 상세 `jetson/구현기록.md`.

## Pi5 — Basalt 입력 보호

- `/home/user/nomad_ws/src/basalt_ros/src/imu_subscriber.cpp`, `include/basalt_ros/imu_subscriber.hpp`, 새 `imu_timestamp_guard.hpp`.
- 원래 ROS stamp를 정수ns로 보존하고 combined/분리gyro·accel/최종큐에 단조성 가드를 적용했다. 중복·역순은 제외하고 이후 정상 입력은 자동으로 수용한다. split 보간은 정수시간차 기반, callbacks는 mutex로 보호한다. 제외수·시각차 경고는steady clock최대5초1회다. Basalt 알고리즘 본체의 assertion은 삭제하지 않았다.
- 기존 `/home/user/nomad_ros.sh` native Humble 환경에서 `cmake --build /home/user/nomad_ws/build/basalt_ros --target vio_backend_node test_subscriber -j4`, 이어 `cmake --install` 성공. 기존 CMake가 의존 vio_utils도 증분 빌드했다.
- 노트북과Pi5에서같은 시간가드2048조건PASS(합산하지 않음). epoch1ns 정밀도·초경계·중복·실제14.93/3.12ms역행·100Hz정상입력·이후복구를 확인했다. build symlink 구조여서 backend 미실행을 확인한 뒤 빌드했다.
- 백업 `/home/user/nomad_ws/log/imu_timestamp_guard_20261110_163020/`. 실제 명령/성공원문 `pi5/results/apply_pi5.sh`, `native_result.json`, `native_build_console.log`, `native_install.log`; 상세 `pi5/results/완료.md`.

## Pi4 — 일시 대기 자동복귀와 최신 입력

- headless플래닝에서 telemetry stamp/수신age 초과·driver endpoint 부재는 출력0 대기로 분리했다. 새 유효 명령/신선telemetry/driver가 돌아오면 reset없이 자동복귀한다. 지난 명령을 무조건 연장하지 않는다.
- 사용자STOP·실제VESCfault·과전류/비정상전압·극단ERPM·clock/timer·출력소유충돌은 기존 잠금을 유지한다. pause 중 물리fault도 정확히Fault로 기록한다. 수동/commissioning의 기존 정책은 그대로다.
- endpoint0개는대기, 실제중복command/telemetry 또는다른구동publisher경쟁은잠금이다. graph검사는100ms캐시재사용. reason/telemetryage/graphcounts/fault/current/voltage/reset로그최대1Hz.
- 상태/odom수신QoS깊이1, 역순/중복stamp가수신신선도를갱신하지 않도록 변경했다. worker의옛상태만실패하고현재입력이복구되면마지막유효결과를원래시각그대로사용할수있다. 현재상태·지도·자세·목표/epoch·결과timeout·충돌을다시검사하고stamp를새로찍지않는다.
- 최소1000ERPM/feedback상한1200/조향±35°/기존future허용0.2초·기하설정은 보존했다. 실제구동환산보정값을 새로 측정한 것이 아니다.
- 제어·플래닝native빌드/설치exit0. 제어및격리ROS2/2PASS, 플래닝3/3PASS, 독립raw C++573조건PASS. controller_node/planner_node/libnomad_raw_trial.so만 원자 설치했다.
- 백업 `/home/user/nomad_cpp_ws/log/recovery_wait_20261110/`; controller와raw공유라이브러리는함께복구해야 한다. 별도실행중commissiondriver는건드리지않았다. 실제명령 `pi4/results/native_apply_build.sh`, 결과 `native_result.json`, `completion.json`; 상세 `pi4/완료기록.md`.

## GUI — 시작 전 시각 맞춤과 안내

- 기존clock_sync는hostepoch를받은뒤sudo인증을처리해그대기만큼보드가뒤처질수있었다. sudo-v를READY앞으로옮겨인증을끝낸뒤hostepoch를보내도록 수정했다. 이것이 당시0.23초오차의단일확정원인이라고 단정하지 않는다.
- 설정완료후독립read-onlyprobe로offset추정/RTT불확실성을기록하고합이0.15초이내인지확인한다.0.2초future허용자체는무작정늘리지않았다. 노트북wallclock이probe중50ms이상변하면실패로구분한다. 시각은시작전에만맞추며이번작업중실제clock함수는실행하지않았다.
- clock실패를무조건비밀번호문제로안내하던문구를연결/시각차이안내로정정했다. 새clock7검사+기존GUIplanning6검사=13PASS. 지연된인증을흉내낸localpeer만사용하고SSH/sudo/date는실행하지않았다. 별도read-only코드리뷰도수행했다.
- 공유GUI6파일: clock_sync.py/startup.py/planning_client.py/README.md/remote/start_jetson.sh의IMU100설명/tests/test_clock_sync.py.
- GUI ‘기록 열기’ 기본경로는기존변경대로 `/home/user/samba/shared/NOMAD_모듈별_통합_20261104/주행기록/`다. launcher와실시간창모두공통함수사용을재확인했다. 현재켜진창은재실행이필요하며이번에창을닫거나재시작하지않았다.
- feat/gui백업commit `3993509eef98f0ee529af60837760ab72fdbd282`, parentf348652/tree0054f81. GitHub API create_tree/create_commit/update_ref(expected_sha,force=false) 및 후속ref검증완료. CLIpush/pull/clone/checkout/reset/stash는하지않았다. 주행데이터/로그/인증정보는커밋하지않았다.

## 한계와 다음 실행

센서 실제ODR/통신지연 감소/장시간VIO안정성/실차자동복귀는 아직 미검증이다. 가짜입력·격리ROS 통과를 실제 주행 성공으로 기록하지 않는다. GNSS유효fix문제·LiDAR일부checksum·지도Positive capture 오류의근본원인·기록초기vio_compare오류는이번완료범위밖이다.

사용자는 기존 공유GUI를 재실행해 **시험 시작 → 플래너 연결**을 사용한다. 기록 열기는 공유주행기록폴더에서 연다. 실행 후 새diagnostic의IMU raw/outputHz,역순제외수,wall-fixed차이,상태source/receiveage와PLANNING_WAIT사유로재발을구분할수있다. 이번작업에서원복은하지않았다.
