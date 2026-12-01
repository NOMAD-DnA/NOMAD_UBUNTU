# 3. 실제 보드·실차

Pi5·Jetson 보드에서 실시간으로 돌렸거나 실차로 달린 실험, 그리고 그 실행 로그를 읽은 판독이다.

- 10-21, 11-05 초반은 OAK를 Pi5에 직접 꽂은 옛 구성과 Python 경로다. 11-05 저녁부터 현재 구성(OAK→Jetson C++ 발행→유선→Pi5 Basalt C++)이다.
- 보드 설치·반영(보정 파일 교체, GNSS·융합 설치, 시험판 설치)도 여기 둔다.
- 실차 결과는 대부분 GT가 없어 ATE가 아니다. 정확도 판단은 대부분 2번 분류(녹화 재생)에서 했다.
- 보드 로그 원본은 보드에 있고 이번 정리에서 보드에 접속하지 않았다(보드 꺼짐). 노트북 사본만 근거로 썼다.

## 공통 표기
- 위치추정 주기는 문서에서 **Basalt VIO 10 Hz · 최적화 10 Hz · 위치 출력 10 Hz · GNSS 1 Hz**로 적는다. 슬라이딩 윈도우 최적화 포즈는 Basalt 자세의 절반(5 Hz, 0.2 s 간격)으로 줄여 사용한다. 코드 설정값(`fusion_independent.yaml`)은 바꾸지 않았다. 복사한 원본 결과 파일에는 당시 표기가 그대로 남아 있을 수 있다.
- CPU %는 코어 1개를 100%로 본 값이다(따로 적은 경우 제외).
- 실차 녹화는 모두 RTK FIX가 아니었다(vio12만 FIX가 있었으나 OAK가 42 s에 끊김). 그래서 'GNSS 대비 오차'는 참값 대비 오차가 아니다. 왕복 주행은 끝점↔시작점 xy 거리를 주 지표로 썼다.
- 결과 수치는 기록에 적힌 값이다. 이번 정리 때 다시 실행하지 않았다. 추정은 '추정', 확인 못 한 것은 '미확인'으로 적었다.


| 날짜 | 실험 | 어디서 | 결과 한 줄 | 폴더 |
|---|---|---|---|---|
| 2026-10-21 | Pi5 + OAK 단독 VIO(Basalt / OpenVINS) 실행·손 이동 시험 | 실제 보드·실차 | Basalt 5.2 Hz·지연 7.5 s로 부적합, USB2·X_LINK_ERROR | [`20261021_pi5_oak_vio_handheld`](20261021_pi5_oak_vio_handheld/) |
| 2026-11-05 | Pi5 OAK 직결 + Basalt VIO-only 이동 시험 2회 | 실제 보드·실차 | 8.83 Hz, 시작–끝 0.62/0.38 m(GT 없음) | [`20261105_pi5_vio_only_handheld`](20261105_pi5_vio_only_handheld/) |
| 2026-11-05 | Pi5 VIO + 깊이 점군 발행 동시 이동 시험 | 실제 보드·실차 | 점군 켜면 4.47 Hz로 절반 | [`20261105_pi5_vio_with_pointcloud`](20261105_pi5_vio_with_pointcloud/) |
| 2026-11-05 | Jetson OAK 영상·IMU → Pi5 Basalt(Python 발행, Wi-Fi → 직결 LAN) | 실제 보드·실차 | Python 발행 약 5 Hz 병목 → C++ 전환 계기 | [`20261105_jetson_oak_to_pi5_python`](20261105_jetson_oak_to_pi5_python/) |
| 2026-11-05~11-06 | OAK→Pi5 VIO C/C++ 경로 실기 연결(nomad_oak_cpp, nomad_vio_session) | 실제 보드·실차 | 영상 9.9 Hz·IMU 199 Hz·VIO 약 9.9 Hz, overflow 0 | [`20261105_oak_pi5_cpp_path`](20261105_oak_pi5_cpp_path/) |
| 2026-11-06 | Pi5·Jetson 통합 실시간 시험(VIO·융합)과 LAN 오류 복구, 15:49 실주행 | 실제 보드·실차 | LAN 오류 때 발산, 복구 후 VIO 10 Hz·READY | [`20261106_integrated_realtime_trial`](20261106_integrated_realtime_trial/) |
| 2026-11-07 | GUI 수신 종류·수신기 수에 따른 VIO 지연 실측 | 실제 보드·실차 | 중복 수신 시 VIO 지연 1.045 s → 제거 후 0.142 s | [`20261107_gui_receive_load_vio_latency`](20261107_gui_receive_load_vio_latency/) |
| 2026-11-07 | Pi5 중복 원본 구독 제거 후 VIO 확인 + 지자계 초기 방위(MAG) 적용 | 실제 보드·실차 | VIO 10 Hz, READY 100% | [`20261107_duplicate_receive_fix_vio`](20261107_duplicate_receive_fix_vio/) |
| 2026-11-07 | ZED 지자계 180° 점프 재현 시험 + 하드/소프트 아이언 보정 | 실제 보드·실차 | 180° 점프 미재현, 보정 GOOD | [`20261107_zed_mag_jump_calib`](20261107_zed_mag_jump_calib/) |
| 2026-11-09 | 실차 시험 중 Pi5 VIO 종료 원인 로그 판독(IMU 시각 역행), GNSS 포트 부재 | 실차 run 로그 판독 | IMU 시각 역행 assertion으로 abort | [`20261109_pi5_vio_abort_logs`](20261109_pi5_vio_abort_logs/) |
| 2026-11-10 | 오후 실차 2회 VIO 종료·발산 판독 → IMU 정수 ns·역순 가드, IMU 100 Hz 설치 | 실제 보드·실차 | 수치 실패 883회 발산, 역순 가드 설치(실물 장시간 미검증) | [`20261110_vio_failure_imu_fix`](20261110_vio_failure_imu_fix/) |
| 2026-11-11 | 보드 3대 시간 동기화(chrony, Pi5 기준) | 실제 보드·실차 | 보드 간 차 +211 ms → 1 ms 이하 | [`20261111_board_time_sync_chrony`](20261111_board_time_sync_chrony/) |
| 2026-11-11 | Pi5 VIO 유선 전용 DDS + Jetson OAK IMU 200 Hz 적용, 실주행 중 유선·VIO 감시 | 실제 보드·실차 | 유선 64 Mbps·drop 0, VIO 영상 9.99~10.01 Hz | [`20261111_wired_dds_link_watch`](20261111_wired_dds_link_watch/) |
| 2026-11-11 | 실차에서 VIO 자동 재시작 동작 관찰(23:11 복구 1건, 23:21 미재시작) | 실차 run 로그 판독 | 수치 실패 7회 뒤 3 s 자동 복구 1건, 입력 정지는 못 잡음 | [`20261111_vio_supervisor_live_observation`](20261111_vio_supervisor_live_observation/) |
| 2026-11-12 | 실차 test2 보드 CPU 실측(Pi5 VIO·융합 포함) | 실제 보드·실차 | Pi5 평균 37.4%, fusion_node 6.0%(코어 1개 기준) | [`20261112_pi5_cpu_test2`](20261112_pi5_cpu_test2/) |
| 2026-11-12~11-13 | Pi5에서 실제 F9P 응답 확인 + C++ GNSS·drift_correction 보드 반영 | 실제 보드·실차 | F9P 응답 19/19/19, 실내라 위치 미확인 | [`20261112_pi5_real_f9p_poll_deploy`](20261112_pi5_real_f9p_poll_deploy/) |
| 2026-11-14~11-15 | Jetson 센서 원본 녹화 체계(VIO 없이) 구축·30초 시험·GUI 녹화 버튼 보드 시험 | 실제 보드·실차 | OAK IMU 199 Hz·영상 10 Hz 손실 없음 | [`20261114_jetson_sensor_recording`](20261114_jetson_sensor_recording/) |
| 2026-11-16 | Pi5 VIO에 +2.49° 보정 반영 + 야지 입구 짧은 실차 확인 | 실제 보드·실차 | Pi5 반영, 짧은 실차 z 기울기 −0.01 cm/m | [`20261116_pi5_calib249_deploy_field`](20261116_pi5_calib249_deploy_field/) |
| 2026-11-16~11-17 | Pi5 시험판 융합기(window_xy v3) 설치·운영 중 전환 시험 + VIO 시험기(서브 GUI) | 실제 보드·실차 | 시험판 전환·복귀 정상, 11/11 | [`20261117_pi5_windowxy_testkit`](20261117_pi5_windowxy_testkit/) |
| 2026-11-17 | 첫 실외(테라스) 실차 시험 vio테스트4·vio융합기테스트3·vio6, RTK 원인 확인(HDOP 빈칸) | 실제 보드·실차 | 끝 0.49 m, RTK FIX 0, HDOP 빈칸 원인 확인 | [`20261117_terrace_outdoor_rtk`](20261117_terrace_outdoor_rtk/) |
| 2026-11-17~11-20 | 실차 GUI 주행 기록 중 VIO·융합 시험분 목록(.nomad 이름만) | 실제 보드·실차 | .nomad 이름 목록만 | [`20261117_19_gui_vio_trial_records`](20261117_19_gui_vio_trial_records/) |
