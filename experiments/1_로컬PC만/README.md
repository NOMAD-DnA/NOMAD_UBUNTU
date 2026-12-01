# 1. 로컬 PC만

노트북에서만 돌린 실험이다. 실제 보드에서 실시간으로 돈 것이 아니다.

- **Gazebo 시뮬레이션**(10월): VIO 후보 비교, Ceres 융합 초기 개발, GNSS 소실. GNSS도 GT에서 만든 모의값이라 실물 성능이 아니다.
- **합성(가짜) 입력 검사**(11월): 융합기·감시기·GNSS 수신기의 시나리오·단위 검사. 일부는 **같은 합성 검사를 Pi5에서도** 돌렸다(표시: 노트북+Pi5(합성)). 입력이 가짜라서 보드 실기 시험으로 분류하지 않았다.
- **노트북 + 실물 센서**: OAK·LiDAR(10-19), F9P(10-29)를 노트북에 직접 연결한 시험. 보드가 아니어서 여기 둔다.

이 분류의 결과는 실제 차량 정확도를 뜻하지 않는다.

## 공통 표기
- 위치추정 주기는 문서에서 **Basalt VIO 10 Hz · 최적화 10 Hz · 위치 출력 10 Hz · GNSS 1 Hz**로 적는다. 슬라이딩 윈도우 최적화 포즈는 Basalt 자세의 절반(5 Hz, 0.2 s 간격)으로 줄여 사용한다. 코드 설정값(`fusion_independent.yaml`)은 바꾸지 않았다. 복사한 원본 결과 파일에는 당시 표기가 그대로 남아 있을 수 있다.
- CPU %는 코어 1개를 100%로 본 값이다(따로 적은 경우 제외).
- 실차 녹화는 모두 RTK FIX가 아니었다(vio12만 FIX가 있었으나 OAK가 42 s에 끊김). 그래서 'GNSS 대비 오차'는 참값 대비 오차가 아니다. 왕복 주행은 끝점↔시작점 xy 거리를 주 지표로 썼다.
- 결과 수치는 기록에 적힌 값이다. 이번 정리 때 다시 실행하지 않았다. 추정은 '추정', 확인 못 한 것은 '미확인'으로 적었다.


| 날짜 | 실험 | 어디서 | 결과 한 줄 | 폴더 |
|---|---|---|---|---|
| 2026-10-03 | Gazebo 자율주행 틀에 VIO 위치 연결 시험(GT·VINS·ORB·OpenVINS) | 노트북 | GT·VINS 도착(0.34/0.33 m), ORB 미도착, OpenVINS 발산 | [`20261003_vio_sim_autonomy_link`](20261003_vio_sim_autonomy_link/) |
| 2026-10-04 | VIO 6종 실시간 벤치마크(Gazebo bag 4코스 × 6종 = 24조건) | 노트북 | Basalt가 대부분 코스에서 ATE 작음, CPU 161~214% | [`20261004_vio_benchmark_realtime24`](20261004_vio_benchmark_realtime24/) |
| 2026-10-04 | 8번 맵 후진 복귀·유턴 복귀 VIO 6종 비교(12조건) | 노트북 | Basalt 0.28/0.84 m, OpenVINS·ROVIO 후진 발산 | [`20261004_vio_benchmark_map8_return`](20261004_vio_benchmark_map8_return/) |
| 2026-10-07~10-12 (실험은 10-10) | Ceres 외부 GNSS·VIO 융합기 시뮬레이션 실험 1~5 | 노트북 | 모의 RTK 약 0.03 m, 실험5 융합 0.275 m(VIO 1.777 m), 복합 조건 실패 | [`20261010_gnss_vio_fusion_sim_exp1to5`](20261010_gnss_vio_fusion_sim_exp1to5/) |
| 2026-10-18 | VINS-Fusion 이상치 제거 순서 변경 — 오류 주입 비교 | 노트북 | 최대 차 22.3→5.8 mm, 큰 스파이크 재현 안 됨 | [`20261018_vins_outlier_order_check`](20261018_vins_outlier_order_check/) |
| 2026-10-19 | 노트북 직결 OAK VIO + 2D LiDAR 누적 지도·외부 보정(실물 센서, 보드 아님) | 노트북+실물 센서 | 439스캔 누적·외부 보정 통과, 정량 평가 없음 | [`20261019_oak_vio_lidar_laptop_live`](20261019_oak_vio_lidar_laptop_live/) |
| 2026-10-22 | Basalt 라이브 vs 같은 입력 재생, 융합 부하 비교 + 큰 오차 원인(풀 시야 가림) | 노트북 | 라이브=재생 0.1746 m, 융합 0.1884 m, 큰 오차는 풀 가림 | [`20261022_basalt_live_vs_replay_fusion_load`](20261022_basalt_live_vs_replay_fusion_load/) |
| 2026-10-25~10-26 | GNSS 소실 구간 시뮬레이션: 창 최적화(Opti) vs EKF vs Adaptive Q EKF | 노트북 | 공장 RMSE VIO 9.6 / Opti 7.2 / EKF 10.3 m | [`20261025_gnss_outage_sim_opti_ekf`](20261025_gnss_outage_sim_opti_ekf/) |
| 2026-10-29 | 노트북 직결 ZED-F9P 단독 / RTK FLOAT 정지 분산(실물 수신기, 보드 아님) | 노트북+실물 센서 | RTK FLOAT 수평 1σ 0.38 m, FIX 없음 | [`20261029_f9p_rtk_float_static_laptop`](20261029_f9p_rtk_float_static_laptop/) |
| 2026-11-06 | 독립 C++ 융합기(GNSS/VIO/ZED) 합성 시나리오 검사 + 공용 위치 출력 검사 | 노트북+Pi5(합성) | Pi5 합성 127검사·공용 출력 58검사 PASS | [`20261106_fusion_node_synthetic`](20261106_fusion_node_synthetic/) |
| 2026-11-11 | VIO 실패 감지(1단계)·자동 재시작 감시기 nomad_vio_supervisor(2단계) 시나리오 검사 | 노트북+Pi5(합성) | PC·Pi5 9/9, 10/10 PASS(합성) | [`20261111_vio_supervisor_scenarios`](20261111_vio_supervisor_scenarios/) |
| 2026-11-12 | GNSS 수신기 C++ 재작성(nomad_gnss, RTK 중계) 검사 — 가짜 F9P | 노트북+Pi5(합성) | 14/14, 62/62, 12/12 PASS(가짜 F9P) | [`20261112_gnss_cpp_unit_tests`](20261112_gnss_cpp_unit_tests/) |
| 2026-11-13 | 융합 GNSS 드리프트 보정(drift_correction) 단위·합성 검사 | 노트북+Pi5(합성) | 24/24 등 통과, 합성 yaw 오차 1° 미만 | [`20261113_drift_correction_synthetic`](20261113_drift_correction_synthetic/) |
