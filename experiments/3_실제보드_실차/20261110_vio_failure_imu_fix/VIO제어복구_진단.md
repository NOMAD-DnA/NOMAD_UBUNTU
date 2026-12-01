# VIO 종료·제어 재잠금 읽기 진단

## 2026-11-10 15:48 KST 이후 — VIO 재실행 후 제어 재잠금 읽기 진단

- 사용자 승인 범위: Pi5 VIO·융합 종료 로그 및 Pi4 플래너·제어기 로그/복구 조건 소스 읽기만. 코드 수정·빌드·리셋·재시작·구동·시각 설정 변경 없음. 사용자에게 결과와 변경 범위를 먼저 설명한 뒤 후속 수정 승인을 받는다.
- 실제 조회: 노트북의 기존 `control.run_remote`로 `user@<PI5_IP>`, `user@<PI4_IP>`에 읽기 셸을 전달했다. 모델은 각각 Pi5 B Rev1.0/Pi4 B Rev1.5. 원격 `ps`, 현재 run 포인터, 최신 실행 로그 tail/행 번호, 해당 C++·셸 소스만 조회했다. 인증정보는 기록하지 않는다.
- Pi5 최신 run `/home/user/nomad_ws/log/visual_trial_20261110_154332_8430`: `vio_before_restart_20261110_154551_8964.log`에서 내부 상대 IMU 시각 -7,407,565ns가 현재 적분 시각7,523,891ns보다14.931456ms 앞서 `preintegration.h:82` assertion 후 backend8611 abort. 다음 `vio_before_restart_20261110_154612_9160.log`도4,452,350ns/7,574,526ns, 3.122176ms 역행으로 backend9049 abort. 첫 종료는 마지막 정상 입력15:45:40.499~frontend SIGINT15:45:44.652 사이, 두번째는15:45:57.202~15:46:00.256 사이로 한정한다. 다른 최신 run에서도 동일 assertion 확인.
- 마지막 VIO는15:46:12.589 기동 후 영상 약10Hz/IMU 약200Hz 로그를 유지하다15:47:17 SIGINT로 정상 종료. fusion도동시각SIGINT만있음. 15:48:32 조회 시 VIO/fusion 실행 프로세스 없음. SIGINT 발송주체나 실제 추정 정확도는 조회하지 않았다.
- Pi5 현행 `basalt_ros/src/imu_subscriber.cpp:145~163`는 stamp를 double(ms) 경유 ns로 바꿔 큐에 넣으며 중복·역순 가드가 없다. `vio_backend.cpp:52~53`가 이 큐를 Basalt에 직접 연결한다. `sqrt_keypoint_vio.cpp:241~254`도 적분 중 매 샘플의 단조성을 검사하지 않는다. preintegration.h:163~174에서 구간 시작시각을 빼므로 위 수치는 epoch가 아닌 영상 구간 시작 기준 상대ns이다.
- 사용자 보드 간 시간 차이 질문: **일정한 보드 간 시차**에 의한 신선도/정합 문제와 **같은 적분 흐름의 시각 역행**은 구분한다. 다만 실행 중 시계 보정이 발행 stamp에 반영되어 뒤로 뛰면 연관 가능하다. OAK 발행 시각 생성·시계 보정·전달/수신 경로 중 실제 발생 지점은 원본 입력 시계열이 없어 미확정. 보드 시계 차이나 LAN이 확정 원인이라고 기록하지 않는다. 새 Jetson 접속/시각 변경은 하지 않았다.
- Pi4 최신 run `/home/user/nomad_cpp_ws/log/planning_output_20261110_154453_5438`: planner.log72의15:45:43.809 `LOCALIZATION_NOT_READY` → controller.log67의15:45:43.811 정상 LPP pause/reset0 → controller.log75의15:45:51.601 `planning pause lost valid hardware/driver; reset required`, reset1. planner.log79에서15:45:54.421 `LPP_CANDIDATE_RECOVERED`가 되어도 제어 잠금 유지. 이전15:36:18 실행도 같은 사유였다.
- Pi4 `controller_node.cpp:362~365` pause 분기는 raw 상태가Stopped아님/activeHealthyfalse/exclusiveDriverReadyfalse 중 하나면 activeStop호출. activeStop:721~730은 headless_blocked를true로 만들고 activeReset:709~715만 해제한다. 기존 자동복귀 수정에 이 잔여 분기가 남아 있음은 확정. telemetry지연·graphcount변화·실제fault 중 어느 세부조건이었는지는 당시 검사값 로그가 없어 미확정. driver 로그의 정상 연결/SIGINT만으로 VESC고장·USB분리로 단정하지 않는다. 15:48:39 조회 시 Pi4 planner/controller/driver없고 gui_server만 존재. 실행 로그에서 최소주행1000 반영도 확인.
- 수정 제안(미실행): Pi5 정수ns변환/중복·역순IMU제외 및 제외횟수·시차 로그. Basalt assertion삭제나 임의현재시각 재타임스탬프는 하지 않는다. Pi4 일시적telemetry/driver준비대기는 출력0·조건정상화후자동복귀로 분리하고, 사용자STOP/실제구동fault는 유지하며 실패항목별 로그를 추가한다. 후속 별도승인 필요.
- 근거: `관련자료/VIO_제어복구_읽기_20261110/`의 read_pi5.sh, pi5_initial.json, pi4_initial.json, pi4_final.json, nomad_vio_time_source.json, nomad_vio_integration.json. 조회 실패/복구 작업 없음.

