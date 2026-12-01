# 위치추정·VIO 실험 기록 (2026-10 ~ 2026-11)

이 폴더는 위치추정(VIO·GNSS·융합·시간 동기·OAK→Pi5 센서 경로) 실험을 **어디서 돌렸는지**에 따라 나눠 정리한 것이다. 코드 자체는 저장소의 `src/`, `dev/`, `config/`, `scripts/`, `tools/`에 있다.

## 폴더 나누기

| 폴더 | 뜻 | 개수 |
|---|---|---|
| [`1_로컬PC만/`](1_로컬PC만/) | 노트북에서만 돌린 것. Gazebo 시뮬레이션, 합성(가짜) 입력 시나리오·단위 검사. 실물 센서를 노트북에 직접 꽂은 시험 2건도 여기 둠(보드 아님). | 13 |
| [`2_보드녹화본_노트북재생/`](2_보드녹화본_노트북재생/) | Pi5·Jetson에서 **녹화한 실제 센서 데이터**를 노트북에서 재생·분석한 것. **실제 라즈베리파이(Pi5) 실험은 녹화본으로 노트북에서 재현**했다. | 24 |
| [`3_실제보드_실차/`](3_실제보드_실차/) | Pi5·Jetson 보드에서 실시간으로 돌렸거나 실차로 달린 것, 그 실행 로그를 읽은 것. | 21 |

전체 58건.

## 표시(범례)

| 표시 | 뜻 |
|---|---|
| 노트북 | 노트북에서만 실행 |
| 노트북+실물 센서 | 실물 센서를 노트북 USB에 직접 연결(보드 아님) |
| 노트북+Pi5(합성) | 같은 합성 검사를 노트북과 Pi5 양쪽에서 실행. 실센서 입력 없음 |
| 보드 녹화 → 노트북 | Jetson 녹화 bag(또는 GUI 기록)을 노트북에서 재생 |
| 실제 보드·실차 | 보드 실시간 실행 또는 실차 주행 |
| 단일 기록 | 세 기록(GPT/Codex, Claude, 컴퓨터 파일) 중 하나에만 나옴. 원본 로그 근거는 있음 |
| 기록 불일치 | 기록끼리 날짜·위치·수치가 달랐던 항목. 처리 방법은 [`기록_대조표.md`](기록_대조표.md) |

각 실험 폴더(`YYYYMMDD_이름`)에는 `README.md`(목적, 어디서·어떤 데이터, 코드 판, 실제 실행 이력과 재현용 명령, 결과 수치, 결론·한계, 근거 기록)와 작은 결과 파일(각 1 MB 미만)이 있다.

## 올리지 않은 것
- 원본 bag·녹화 폴더(녹화 하나 2.5~25 GB), 영상(mp4·mjpeg), GUI 주행 기록(`.nomad`), 결과 bag, 생성 html.
- 실제 위치 좌표가 들어 있는 파일(GNSS 원 로그, 일부 json). 자동 검사에서 위경도로 보이는 값이 있으면 복사하지 않았다.
- 위성지도 캡처, 실제 장소 사진이 들어간 그림.
- 인증 정보(NTRIP 계정 등), ssh 정보.
- 복사한 문서 안의 내부 IP는 `<PI5_IP>`, `<JETSON_IP>`, `<PI4_IP>`, `<LAPTOP_IP>`, `<PRIVATE_IP>`로 바꿨다. 바꾼 파일은 각 README 표에 적었다.
- 무효 실행(`fusion_replay_20261116_021045`, `*_FAILED_param_int`, 남은 노드로 오염된 1차 pitch 스윕 등)은 결과로 쓰지 않았다.

## 공통 표기
- 위치추정 주기는 문서에서 **Basalt VIO 10 Hz · 최적화 10 Hz · 위치 출력 10 Hz · GNSS 1 Hz**로 적는다. 슬라이딩 윈도우 최적화 포즈는 Basalt 자세의 절반(5 Hz, 0.2 s 간격)으로 줄여 사용한다. 코드 설정값(`fusion_independent.yaml`)은 바꾸지 않았다. 복사한 원본 결과 파일에는 당시 표기가 그대로 남아 있을 수 있다.
- CPU %는 코어 1개를 100%로 본 값이다(따로 적은 경우 제외).
- 실차 녹화는 모두 RTK FIX가 아니었다(vio12만 FIX가 있었으나 OAK가 42 s에 끊김). 그래서 'GNSS 대비 오차'는 참값 대비 오차가 아니다. 왕복 주행은 끝점↔시작점 xy 거리를 주 지표로 썼다.
- 결과 수치는 기록에 적힌 값이다. 이번 정리 때 다시 실행하지 않았다. 추정은 '추정', 확인 못 한 것은 '미확인'으로 적었다.

## 전체 실험 표

### 1. 로컬 PC만
| 날짜 | 실험 | 어디서 | 결과 한 줄 | 근거 기록 | 폴더 |
|---|---|---|---|---|---|
| 2026-10-03 | Gazebo 자율주행 틀에 VIO 위치 연결 시험(GT·VINS·ORB·OpenVINS) | 노트북 | GT·VINS 도착(0.34/0.33 m), ORB 미도착, OpenVINS 발산 | log/VIO_자율주행/로그기록.md 26~52행 | [`20261003_vio_sim_autonomy_link`](1_로컬PC만/20261003_vio_sim_autonomy_link/) |
| 2026-10-04 | VIO 6종 실시간 벤치마크(Gazebo bag 4코스 × 6종 = 24조건) | 노트북 | Basalt가 대부분 코스에서 ATE 작음, CPU 161~214% | log/VIO_벤치마크/로그기록.md 99~126, 179~182행 | [`20261004_vio_benchmark_realtime24`](1_로컬PC만/20261004_vio_benchmark_realtime24/) |
| 2026-10-04 | 8번 맵 후진 복귀·유턴 복귀 VIO 6종 비교(12조건) | 노트북 | Basalt 0.28/0.84 m, OpenVINS·ROVIO 후진 발산 | log/VIO_벤치마크/로그기록.md 139~177행 | [`20261004_vio_benchmark_map8_return`](1_로컬PC만/20261004_vio_benchmark_map8_return/) |
| 2026-10-07~10-12 (실험은 10-10) | Ceres 외부 GNSS·VIO 융합기 시뮬레이션 실험 1~5 | 노트북 | 모의 RTK 약 0.03 m, 실험5 융합 0.275 m(VIO 1.777 m), 복합 조건 실패 | log/GPS_융합/로그기록.md 3~30, 249~583행 | [`20261010_gnss_vio_fusion_sim_exp1to5`](1_로컬PC만/20261010_gnss_vio_fusion_sim_exp1to5/) |
| 2026-10-18 | VINS-Fusion 이상치 제거 순서 변경 — 오류 주입 비교 | 노트북 | 최대 차 22.3→5.8 mm, 큰 스파이크 재현 안 됨 | log/VINS_Fusion/로그기록.md | [`20261018_vins_outlier_order_check`](1_로컬PC만/20261018_vins_outlier_order_check/) |
| 2026-10-19 | 노트북 직결 OAK VIO + 2D LiDAR 누적 지도·외부 보정(실물 센서, 보드 아님) | 노트북+실물 센서 | 439스캔 누적·외부 보정 통과, 정량 평가 없음 | log/YDLIDAR_G2/로그기록.md 30~160행 | [`20261019_oak_vio_lidar_laptop_live`](1_로컬PC만/20261019_oak_vio_lidar_laptop_live/) |
| 2026-10-22 | Basalt 라이브 vs 같은 입력 재생, 융합 부하 비교 + 큰 오차 원인(풀 시야 가림) | 노트북 | 라이브=재생 0.1746 m, 융합 0.1884 m, 큰 오차는 풀 가림 | log/GPS_융합/로그기록.md 640~666행 | [`20261022_basalt_live_vs_replay_fusion_load`](1_로컬PC만/20261022_basalt_live_vs_replay_fusion_load/) |
| 2026-10-25~10-26 | GNSS 소실 구간 시뮬레이션: 창 최적화(Opti) vs EKF vs Adaptive Q EKF | 노트북 | 공장 RMSE VIO 9.6 / Opti 7.2 / EKF 10.3 m | log/GPS_융합/로그기록.md 3~14, 705~907행 | [`20261025_gnss_outage_sim_opti_ekf`](1_로컬PC만/20261025_gnss_outage_sim_opti_ekf/) |
| 2026-10-29 | 노트북 직결 ZED-F9P 단독 / RTK FLOAT 정지 분산(실물 수신기, 보드 아님) | 노트북+실물 센서 | RTK FLOAT 수평 1σ 0.38 m, FIX 없음 | log/GNSS_Pi5_인계/로그기록.md 15~23행 | [`20261029_f9p_rtk_float_static_laptop`](1_로컬PC만/20261029_f9p_rtk_float_static_laptop/) |
| 2026-11-06 | 독립 C++ 융합기(GNSS/VIO/ZED) 합성 시나리오 검사 + 공용 위치 출력 검사 | 노트북+Pi5(합성) | Pi5 합성 127검사·공용 출력 58검사 PASS | 주 로그 885~1005행 | [`20261106_fusion_node_synthetic`](1_로컬PC만/20261106_fusion_node_synthetic/) |
| 2026-11-11 | VIO 실패 감지(1단계)·자동 재시작 감시기 nomad_vio_supervisor(2단계) 시나리오 검사 | 노트북+Pi5(합성) | PC·Pi5 9/9, 10/10 PASS(합성) | 주 로그 2575~2609행 | [`20261111_vio_supervisor_scenarios`](1_로컬PC만/20261111_vio_supervisor_scenarios/) |
| 2026-11-12 | GNSS 수신기 C++ 재작성(nomad_gnss, RTK 중계) 검사 — 가짜 F9P | 노트북+Pi5(합성) | 14/14, 62/62, 12/12 PASS(가짜 F9P) | 주 로그 3128~3168행 | [`20261112_gnss_cpp_unit_tests`](1_로컬PC만/20261112_gnss_cpp_unit_tests/) |
| 2026-11-13 | 융합 GNSS 드리프트 보정(drift_correction) 단위·합성 검사 | 노트북+Pi5(합성) | 24/24 등 통과, 합성 yaw 오차 1° 미만 | 주 로그 3189~3195행 | [`20261113_drift_correction_synthetic`](1_로컬PC만/20261113_drift_correction_synthetic/) |

### 2. 보드 녹화본 → 노트북 재생
| 날짜 | 실험 | 어디서 | 결과 한 줄 | 근거 기록 | 폴더 |
|---|---|---|---|---|---|
| 2026-10-21 | OAK-D Lite 내부·좌우 외부 보정(Pi5에서 체커보드 촬영 → 노트북 계산) | Pi5 촬영 → 노트북 계산 | 재투영 RMS 0.10~0.18 px, 기선 74.1~75.3 mm | log/RaspberryPi_VIO/로그기록.md 29~99행 | [`20261021_oak_camera_calibration`](2_보드녹화본_노트북재생/20261021_oak_camera_calibration/) |
| 2026-11-11 | 실차 15:04 기록 판독: VIO는 정지인데 융합 위치가 흐름(지도 미표시 원인) | 실차 GUI 기록 → 노트북 판독 | VIO 정지인데 융합 약 12 m 떠돎(원인 추정) | 주 로그 2610행(GUI GNSS 끄기), 2714행(정지 중 표류 관측), 3130행 | [`20261111_fused_pose_drift_map_stall`](2_보드녹화본_노트북재생/20261111_fused_pose_drift_map_stall/) |
| 2026-11-13 | 11-11 15:04 실차 정지 기록 재생: window vs drift_correction | 보드 녹화 → 노트북 | window x4/y10/z16 m → drift 0.1~0.3 m(후에 무효 판정) | 주 로그 3189~3216행 | [`20261113_drift_correction_replay_1111`](2_보드녹화본_노트북재생/20261113_drift_correction_replay_1111/) |
| 2026-11-14 | 첫 노트북 VIO 재현(수업공간 주행1 녹화) | 보드 녹화 → 노트북 | 노트북 재현 성공, z −0.36 m 하강 | 주 로그 3727~3738행 | [`20261114_laptop_vio_replay_first`](2_보드녹화본_노트북재생/20261114_laptop_vio_replay_first/) |
| 2026-11-14 | VIO 자세 편향·z 하강 원인 분석(수업공간 주행1) | 보드 녹화 → 노트북 | 자세는 1° 안, 문제는 거리 비례 z 하강 | 주 로그 3788~3797, 3835~3844행 | [`20261114_vio_tilt_z_drop_analysis`](2_보드녹화본_노트북재생/20261114_vio_tilt_z_drop_analysis/) |
| 2026-11-15 | 카메라–IMU pitch 스윕 재생(평지 z 하강 원인) | 보드 녹화 → 노트북 | z 기울기 +1.38 cm/m/°, +2.49°에서 0 | 주 로그 4261~4294행 | [`20261115_vio_pitch_sweep`](2_보드녹화본_노트북재생/20261115_vio_pitch_sweep/) |
| 2026-11-16 | +2.49° 보정 VIO 재생 검증(녹화 3개) | 보드 녹화 → 노트북 | 녹화 3개 모두 z 하강 거의 0, 복귀 오차는 그대로 | 주 로그 4320~4327행 | [`20261116_pitch249_verify_3rec`](2_보드녹화본_노트북재생/20261116_pitch249_verify_3rec/) |
| 2026-11-16 (녹화 11-15 21:05) | 'gnss실험' 녹화 VIO + drift_correction 융합 재생, 원점 복귀 오차 판독 | 보드 녹화 → 노트북 | 복귀 오차 대부분 yaw 드리프트(약 6~9°) | 주 로그 4295~4308, 4334~4354행 | [`20261116_gnss_exp_drift_replay`](2_보드녹화본_노트북재생/20261116_gnss_exp_drift_replay/) |
| 2026-11-16 | ZED 지자계 → OAK IMU 축 회전 계산과 지자계 방위 확인 | 보드 녹화 → 노트북 | 축 회전 계산, 지자계 크기 이상(0.4~1.6 µT) | 주 로그 4309~4318행 | [`20261116_mag_heading_check`](2_보드녹화본_노트북재생/20261116_mag_heading_check/) |
| 2026-11-16 | 야지 주행 GUI 기록 14개 VIO 점검 | 실차 GUI 기록 → 노트북 판독 | 14개 모두 10 Hz·공백 0·점프 0 | 주 로그 4367~4381행 | [`20261116_field_nomad_vio_check`](2_보드녹화본_노트북재생/20261116_field_nomad_vio_check/) |
| 2026-11-16 | 'vio시나리오16일_1' 보정 VIO + 융합 재생, GNSS 제외 대조, window 비교 | 보드 녹화 → 노트북 | drift 개선(4.15→1.34 m)은 부산물로 정정 | 주 로그 4414~4441행 | [`20261116_vio_scenario16_fusion_check`](2_보드녹화본_노트북재생/20261116_vio_scenario16_fusion_check/) |
| 2026-11-16 | 야간 녹화 'vio융합기테스트2' Basalt 발산(Pi5 구성 재현 포함) | 보드 녹화 → 노트북 | 저조도로 약 4 km 발산, 감시기 못 잡음 | 주 로그 4436~4461행 | [`20261116_dark_vio_divergence`](2_보드녹화본_노트북재생/20261116_dark_vio_divergence/) |
| 2026-11-16~17 | window_xy 융합 + 초기 yaw 정렬 방법 비교(GNSS 쌍 / 지자계 / 지자계+직진 GNSS) | 보드 녹화 → 노트북 | 지자계 정렬 경사2 0.31 m, GNSS 쌍 정렬 대부분 실패 | 주 로그 4442~4463, 4490~4562행 | [`20261117_windowxy_initial_yaw_methods`](2_보드녹화본_노트북재생/20261117_windowxy_initial_yaw_methods/) |
| 2026-11-17 | VIO 끊김 모의(경사2 녹화 영상 구간 삭제) — 당시 구성 그대로 | 보드 녹화 → 노트북 | 영상 끊김 → 재시작 0, 복귀 때 201/23 m 점프 | 주 로그 4563~4572행 | [`20261117_vio_camcut`](2_보드녹화본_노트북재생/20261117_vio_camcut/) |
| 2026-11-17 | VIO 실패 판정 기준 정량화 + guard(IMU 비교) + IMU/GNSS 잇기 재생 | 보드 녹화 → 노트북 | IMU 규칙 오탐 0, camcut 8.92 → 0.77 m | 주 로그 4573~4633행 | [`20261117_vio_fail_criteria_guard`](2_보드녹화본_노트북재생/20261117_vio_fail_criteria_guard/) |
| 2026-11-18 | 'vio실험18일'(테라스↔실내 690 s) GNSS 거르기·정렬 고정·복귀 오차 | 보드 녹화 → 노트북 | GNSS 자체 5 m 불일치, 거르기로 끌림 감소·끝 오차 그대로 | 주 로그 4634~4887행 | [`20261118_vio18_gate_loop`](2_보드녹화본_노트북재생/20261118_vio18_gate_loop/) |
| 2026-11-19 | vio10(단독)·vio11(RTK 시도, 실제 DGNSS) 녹화 재생과 window_xy 조정 | 보드 녹화 → 노트북 | vio11 105 s 정렬, 회전 손실 해결, 과적합 가능 | 주 로그 4942~5038행 | [`20261119_vio10_vio11_tuning`](2_보드녹화본_노트북재생/20261119_vio10_vio11_tuning/) |
| 2026-11-20 | vio11 z 고정 / z=VIO 높이, 거르기 1·2·4 m 비교 | 보드 녹화 → 노트북 | z 고정 효과 없음 → z=VIO 높이 채택 | 주 로그 5039~5071행 | [`20261120_vio11_z_options`](2_보드녹화본_노트북재생/20261120_vio11_z_options/) |
| 2026-11-20 | 야지 vio12·vio13 녹화: RTK FIX만 쓰기 재생, vio12 OAK 끊김 | 보드 녹화 → 노트북 | vio12 OAK 42 s 끊김, 두 녹화 모두 융합 출력 0 | 주 로그 5085~5112행 | [`20261120_vio12_vio13_rtkfix_only`](2_보드녹화본_노트북재생/20261120_vio12_vio13_rtkfix_only/) |
| 2026-11-20 | vio13 기준 융합 후보 규칙 결정(거르기·정렬·yaw 고정·높이 VIO) + simple 모드 | 보드 녹화 → 노트북 | 후보 규칙 확정, 끝↔시작 0.50 m(VIO 9.9 m) | 주 로그 5100~5145행 | [`20261120_vio13_candidate_rule`](2_보드녹화본_노트북재생/20261120_vio13_candidate_rule/) |
| 2026-11-21 | GNSS 비용 합치기(GPSCostXYZ)와 창 프레임 5/10 Hz 비교 | 보드 녹화 → 노트북 | XYZ 합치기 동등(중앙 0.015 m), 창 5→10 Hz 이득 작음 | 주 로그 5146~5176행 | [`20261121_gpscostxyz_keyframe_rate`](2_보드녹화본_노트북재생/20261121_gpscostxyz_keyframe_rate/) |
| 2026-11-21 | VIO 끊김 주입(vio13 200~230 s) — 브리지 vs 스위치 vs OAK IMU 사전적분 | 보드 녹화 → 노트북 | ZED 브리지 발산, OAK 사전적분 끝 0.04~0.26 m | 주 로그 5181~5299행 | [`20261121_vio_cut_imu_preint`](2_보드녹화본_노트북재생/20261121_vio_cut_imu_preint/) |
| 2026-11-22 | vio13 전체 구간 VIO+GNSS vs IMU 사전적분+GNSS 비교, 끝점↔시작점 xy | 보드 녹화 → 노트북 | 끝↔시작 xy: VIO 9.91 m, 융합 0.36~0.59 m | 주 로그 5300~5340, 5405~5410행 | [`20261122_vio13_full_compare_closure`](2_보드녹화본_노트북재생/20261122_vio13_full_compare_closure/) |
| 2026-11-24 | 발표용 위치추정 시나리오 시각화(vio13 결과) — 실험 아님 | 보드 녹화 → 노트북 | 시각화만(새 수치 없음) | 주 로그 5405~5455행 | [`20261124_vio13_scenario_visual`](2_보드녹화본_노트북재생/20261124_vio13_scenario_visual/) |

### 3. 실제 보드·실차
| 날짜 | 실험 | 어디서 | 결과 한 줄 | 근거 기록 | 폴더 |
|---|---|---|---|---|---|
| 2026-10-21 | Pi5 + OAK 단독 VIO(Basalt / OpenVINS) 실행·손 이동 시험 | 실제 보드·실차 | Basalt 5.2 Hz·지연 7.5 s로 부적합, USB2·X_LINK_ERROR | log/RaspberryPi_VIO/로그기록.md 3~28행 | [`20261021_pi5_oak_vio_handheld`](3_실제보드_실차/20261021_pi5_oak_vio_handheld/) |
| 2026-11-05 | Pi5 OAK 직결 + Basalt VIO-only 이동 시험 2회 | 실제 보드·실차 | 8.83 Hz, 시작–끝 0.62/0.38 m(GT 없음) | 주 로그 650~692행 | [`20261105_pi5_vio_only_handheld`](3_실제보드_실차/20261105_pi5_vio_only_handheld/) |
| 2026-11-05 | Pi5 VIO + 깊이 점군 발행 동시 이동 시험 | 실제 보드·실차 | 점군 켜면 4.47 Hz로 절반 | 주 로그 693~711행 | [`20261105_pi5_vio_with_pointcloud`](3_실제보드_실차/20261105_pi5_vio_with_pointcloud/) |
| 2026-11-05 | Jetson OAK 영상·IMU → Pi5 Basalt(Python 발행, Wi-Fi → 직결 LAN) | 실제 보드·실차 | Python 발행 약 5 Hz 병목 → C++ 전환 계기 | 주 로그 744~768행 | [`20261105_jetson_oak_to_pi5_python`](3_실제보드_실차/20261105_jetson_oak_to_pi5_python/) |
| 2026-11-05~11-06 | OAK→Pi5 VIO C/C++ 경로 실기 연결(nomad_oak_cpp, nomad_vio_session) | 실제 보드·실차 | 영상 9.9 Hz·IMU 199 Hz·VIO 약 9.9 Hz, overflow 0 | 주 로그 769~849행 | [`20261105_oak_pi5_cpp_path`](3_실제보드_실차/20261105_oak_pi5_cpp_path/) |
| 2026-11-06 | Pi5·Jetson 통합 실시간 시험(VIO·융합)과 LAN 오류 복구, 15:49 실주행 | 실제 보드·실차 | LAN 오류 때 발산, 복구 후 VIO 10 Hz·READY | 주 로그 1006~1025, 1175~1187행 | [`20261106_integrated_realtime_trial`](3_실제보드_실차/20261106_integrated_realtime_trial/) |
| 2026-11-07 | GUI 수신 종류·수신기 수에 따른 VIO 지연 실측 | 실제 보드·실차 | 중복 수신 시 VIO 지연 1.045 s → 제거 후 0.142 s | 주 로그 1329~1421행 | [`20261107_gui_receive_load_vio_latency`](3_실제보드_실차/20261107_gui_receive_load_vio_latency/) |
| 2026-11-07 | Pi5 중복 원본 구독 제거 후 VIO 확인 + 지자계 초기 방위(MAG) 적용 | 실제 보드·실차 | VIO 10 Hz, READY 100% | log/색인.md 257, 267, 273, 279행 | [`20261107_duplicate_receive_fix_vio`](3_실제보드_실차/20261107_duplicate_receive_fix_vio/) |
| 2026-11-07 | ZED 지자계 180° 점프 재현 시험 + 하드/소프트 아이언 보정 | 실제 보드·실차 | 180° 점프 미재현, 보정 GOOD | 주 로그 1520~1560행 | [`20261107_zed_mag_jump_calib`](3_실제보드_실차/20261107_zed_mag_jump_calib/) |
| 2026-11-09 | 실차 시험 중 Pi5 VIO 종료 원인 로그 판독(IMU 시각 역행), GNSS 포트 부재 | 실차 run 로그 판독 | IMU 시각 역행 assertion으로 abort | 주 로그 2078~2205행 | [`20261109_pi5_vio_abort_logs`](3_실제보드_실차/20261109_pi5_vio_abort_logs/) |
| 2026-11-10 | 오후 실차 2회 VIO 종료·발산 판독 → IMU 정수 ns·역순 가드, IMU 100 Hz 설치 | 실제 보드·실차 | 수치 실패 883회 발산, 역순 가드 설치(실물 장시간 미검증) | 주 로그 2293~2440행 | [`20261110_vio_failure_imu_fix`](3_실제보드_실차/20261110_vio_failure_imu_fix/) |
| 2026-11-11 | 보드 3대 시간 동기화(chrony, Pi5 기준) | 실제 보드·실차 | 보드 간 차 +211 ms → 1 ms 이하 | 주 로그 2581~2593, 2658~2701행 | [`20261111_board_time_sync_chrony`](3_실제보드_실차/20261111_board_time_sync_chrony/) |
| 2026-11-11 | Pi5 VIO 유선 전용 DDS + Jetson OAK IMU 200 Hz 적용, 실주행 중 유선·VIO 감시 | 실제 보드·실차 | 유선 64 Mbps·drop 0, VIO 영상 9.99~10.01 Hz | 주 로그 2542~2568, 2776~2814, 2941행 | [`20261111_wired_dds_link_watch`](3_실제보드_실차/20261111_wired_dds_link_watch/) |
| 2026-11-11 | 실차에서 VIO 자동 재시작 동작 관찰(23:11 복구 1건, 23:21 미재시작) | 실차 run 로그 판독 | 수치 실패 7회 뒤 3 s 자동 복구 1건, 입력 정지는 못 잡음 | 주 로그 2933~2940행 | [`20261111_vio_supervisor_live_observation`](3_실제보드_실차/20261111_vio_supervisor_live_observation/) |
| 2026-11-12 | 실차 test2 보드 CPU 실측(Pi5 VIO·융합 포함) | 실제 보드·실차 | Pi5 평균 37.4%, fusion_node 6.0%(코어 1개 기준) | 주 로그 3064~3095, 5168~5176행 | [`20261112_pi5_cpu_test2`](3_실제보드_실차/20261112_pi5_cpu_test2/) |
| 2026-11-12~11-13 | Pi5에서 실제 F9P 응답 확인 + C++ GNSS·drift_correction 보드 반영 | 실제 보드·실차 | F9P 응답 19/19/19, 실내라 위치 미확인 | 주 로그 3161~3168, 3196~3204행 | [`20261112_pi5_real_f9p_poll_deploy`](3_실제보드_실차/20261112_pi5_real_f9p_poll_deploy/) |
| 2026-11-14~11-15 | Jetson 센서 원본 녹화 체계(VIO 없이) 구축·30초 시험·GUI 녹화 버튼 보드 시험 | 실제 보드·실차 | OAK IMU 199 Hz·영상 10 Hz 손실 없음 | 주 로그 3700~3726, 3954~3969행 | [`20261114_jetson_sensor_recording`](3_실제보드_실차/20261114_jetson_sensor_recording/) |
| 2026-11-16 | Pi5 VIO에 +2.49° 보정 반영 + 야지 입구 짧은 실차 확인 | 실제 보드·실차 | Pi5 반영, 짧은 실차 z 기울기 −0.01 cm/m | 주 로그 4355~4365행 | [`20261116_pi5_calib249_deploy_field`](3_실제보드_실차/20261116_pi5_calib249_deploy_field/) |
| 2026-11-16~11-17 | Pi5 시험판 융합기(window_xy v3) 설치·운영 중 전환 시험 + VIO 시험기(서브 GUI) | 실제 보드·실차 | 시험판 전환·복귀 정상, 11/11 | 주 로그 4442~4475행 | [`20261117_pi5_windowxy_testkit`](3_실제보드_실차/20261117_pi5_windowxy_testkit/) |
| 2026-11-17 | 첫 실외(테라스) 실차 시험 vio테스트4·vio융합기테스트3·vio6, RTK 원인 확인(HDOP 빈칸) | 실제 보드·실차 | 끝 0.49 m, RTK FIX 0, HDOP 빈칸 원인 확인 | 주 로그 4476~4489, 4527~4533행 | [`20261117_terrace_outdoor_rtk`](3_실제보드_실차/20261117_terrace_outdoor_rtk/) |
| 2026-11-17~11-20 | 실차 GUI 주행 기록 중 VIO·융합 시험분 목록(.nomad 이름만) | 실제 보드·실차 | .nomad 이름 목록만 | /home/user/samba/shared/NOMAD_모듈별_통합_20261104/주행기록/ (이름 목록) | [`20261117_19_gui_vio_trial_records`](3_실제보드_실차/20261117_19_gui_vio_trial_records/) |

## 근거 기록 경로
'근거 기록'의 `주 로그`는 작성자 노트북의 `log/NOMAD_모듈통합_리팩토링/로그기록.md`다. 다른 `log/…`, `관련자료/…` 경로도 작성자 노트북의 프로젝트 폴더 기준이며 이 저장소에는 없다. 녹화 원본은 팀 공유 폴더 `NOMAD_센서녹화/<날짜>/<시각_이름>/rosbag/`에 있다.
