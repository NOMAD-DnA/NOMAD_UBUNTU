# 2. 보드 녹화본 → 노트북 재생

**실제 라즈베리파이(Pi5) 실험은 녹화본으로 노트북에서 재현했다.** 실차에서는 Jetson이 센서 원본(OAK 좌우 영상·IMU, ZED IMU·지자계, GNSS)을 VIO 없이 녹화하고, 노트북에서 그 녹화를 재생하며 Pi5와 같은 구성의 Basalt VIO와 융합기를 돌렸다. 보드에서 직접 돌린 것이 아니다.

- 녹화: `tools/jetson_recording/`(Jetson). 재생: `tools/laptop_replay/`(노트북 전용). 보기: `tools/laptop_viewer/`(노트북 Python).
- Pi5 구성 재현에는 Pi5 11-11 판 basalt_ros 사본(노트북 `forks/vio_pi5_ws`)을 썼다. 보드 최신본과는 대조하지 못했다.
- window_xy, guard, IMU 사전적분, 후보 규칙은 **노트북 개발본(`dev/fusion_windowxy_laptop/`)에만** 있고 보드에는 반영되지 않았다. Pi5에 설치된 것은 운영판 drift_correction(5dcc)과 시험판 window_xy v3(844e)뿐이다.
- GUI 주행 기록(.nomad, 보드 실시간 출력을 노트북이 저장한 것)을 노트북에서 읽은 판독도 여기 둔다.
- 기준 녹화: 11-20 이후 **vio13**. vio11은 사용자 판단으로 기준에서 뺐다(자료 보존).
- 녹화 1~2개에 맞춘 조정이 많아 과적합 가능성이 있다. 재생 결과는 보드 실시간 결과와 다를 수 있다(재생 지연 최대 0.61 s 관측).

## 공통 표기
- 위치추정 주기는 문서에서 **Basalt VIO 10 Hz · 최적화 10 Hz · 위치 출력 10 Hz · GNSS 1 Hz**로 적는다. 슬라이딩 윈도우 최적화 포즈는 Basalt 자세의 절반(5 Hz, 0.2 s 간격)으로 줄여 사용한다. 코드 설정값(`fusion_independent.yaml`)은 바꾸지 않았다. 복사한 원본 결과 파일에는 당시 표기가 그대로 남아 있을 수 있다.
- CPU %는 코어 1개를 100%로 본 값이다(따로 적은 경우 제외).
- 실차 녹화는 모두 RTK FIX가 아니었다(vio12만 FIX가 있었으나 OAK가 42 s에 끊김). 그래서 'GNSS 대비 오차'는 참값 대비 오차가 아니다. 왕복 주행은 끝점↔시작점 xy 거리를 주 지표로 썼다.
- 결과 수치는 기록에 적힌 값이다. 이번 정리 때 다시 실행하지 않았다. 추정은 '추정', 확인 못 한 것은 '미확인'으로 적었다.


| 날짜 | 실험 | 어디서 | 결과 한 줄 | 폴더 |
|---|---|---|---|---|
| 2026-10-21 | OAK-D Lite 내부·좌우 외부 보정(Pi5에서 체커보드 촬영 → 노트북 계산) | Pi5 촬영 → 노트북 계산 | 재투영 RMS 0.10~0.18 px, 기선 74.1~75.3 mm | [`20261021_oak_camera_calibration`](20261021_oak_camera_calibration/) |
| 2026-11-11 | 실차 15:04 기록 판독: VIO는 정지인데 융합 위치가 흐름(지도 미표시 원인) | 실차 GUI 기록 → 노트북 판독 | VIO 정지인데 융합 약 12 m 떠돎(원인 추정) | [`20261111_fused_pose_drift_map_stall`](20261111_fused_pose_drift_map_stall/) |
| 2026-11-13 | 11-11 15:04 실차 정지 기록 재생: window vs drift_correction | 보드 녹화 → 노트북 | window x4/y10/z16 m → drift 0.1~0.3 m(후에 무효 판정) | [`20261113_drift_correction_replay_1111`](20261113_drift_correction_replay_1111/) |
| 2026-11-14 | 첫 노트북 VIO 재현(수업공간 주행1 녹화) | 보드 녹화 → 노트북 | 노트북 재현 성공, z −0.36 m 하강 | [`20261114_laptop_vio_replay_first`](20261114_laptop_vio_replay_first/) |
| 2026-11-14 | VIO 자세 편향·z 하강 원인 분석(수업공간 주행1) | 보드 녹화 → 노트북 | 자세는 1° 안, 문제는 거리 비례 z 하강 | [`20261114_vio_tilt_z_drop_analysis`](20261114_vio_tilt_z_drop_analysis/) |
| 2026-11-15 | 카메라–IMU pitch 스윕 재생(평지 z 하강 원인) | 보드 녹화 → 노트북 | z 기울기 +1.38 cm/m/°, +2.49°에서 0 | [`20261115_vio_pitch_sweep`](20261115_vio_pitch_sweep/) |
| 2026-11-16 | +2.49° 보정 VIO 재생 검증(녹화 3개) | 보드 녹화 → 노트북 | 녹화 3개 모두 z 하강 거의 0, 복귀 오차는 그대로 | [`20261116_pitch249_verify_3rec`](20261116_pitch249_verify_3rec/) |
| 2026-11-16 (녹화 11-15 21:05) | 'gnss실험' 녹화 VIO + drift_correction 융합 재생, 원점 복귀 오차 판독 | 보드 녹화 → 노트북 | 복귀 오차 대부분 yaw 드리프트(약 6~9°) | [`20261116_gnss_exp_drift_replay`](20261116_gnss_exp_drift_replay/) |
| 2026-11-16 | ZED 지자계 → OAK IMU 축 회전 계산과 지자계 방위 확인 | 보드 녹화 → 노트북 | 축 회전 계산, 지자계 크기 이상(0.4~1.6 µT) | [`20261116_mag_heading_check`](20261116_mag_heading_check/) |
| 2026-11-16 | 야지 주행 GUI 기록 14개 VIO 점검 | 실차 GUI 기록 → 노트북 판독 | 14개 모두 10 Hz·공백 0·점프 0 | [`20261116_field_nomad_vio_check`](20261116_field_nomad_vio_check/) |
| 2026-11-16 | 'vio시나리오16일_1' 보정 VIO + 융합 재생, GNSS 제외 대조, window 비교 | 보드 녹화 → 노트북 | drift 개선(4.15→1.34 m)은 부산물로 정정 | [`20261116_vio_scenario16_fusion_check`](20261116_vio_scenario16_fusion_check/) |
| 2026-11-16 | 야간 녹화 'vio융합기테스트2' Basalt 발산(Pi5 구성 재현 포함) | 보드 녹화 → 노트북 | 저조도로 약 4 km 발산, 감시기 못 잡음 | [`20261116_dark_vio_divergence`](20261116_dark_vio_divergence/) |
| 2026-11-16~17 | window_xy 융합 + 초기 yaw 정렬 방법 비교(GNSS 쌍 / 지자계 / 지자계+직진 GNSS) | 보드 녹화 → 노트북 | 지자계 정렬 경사2 0.31 m, GNSS 쌍 정렬 대부분 실패 | [`20261117_windowxy_initial_yaw_methods`](20261117_windowxy_initial_yaw_methods/) |
| 2026-11-17 | VIO 끊김 모의(경사2 녹화 영상 구간 삭제) — 당시 구성 그대로 | 보드 녹화 → 노트북 | 영상 끊김 → 재시작 0, 복귀 때 201/23 m 점프 | [`20261117_vio_camcut`](20261117_vio_camcut/) |
| 2026-11-17 | VIO 실패 판정 기준 정량화 + guard(IMU 비교) + IMU/GNSS 잇기 재생 | 보드 녹화 → 노트북 | IMU 규칙 오탐 0, camcut 8.92 → 0.77 m | [`20261117_vio_fail_criteria_guard`](20261117_vio_fail_criteria_guard/) |
| 2026-11-18 | 'vio실험18일'(테라스↔실내 690 s) GNSS 거르기·정렬 고정·복귀 오차 | 보드 녹화 → 노트북 | GNSS 자체 5 m 불일치, 거르기로 끌림 감소·끝 오차 그대로 | [`20261118_vio18_gate_loop`](20261118_vio18_gate_loop/) |
| 2026-11-19 | vio10(단독)·vio11(RTK 시도, 실제 DGNSS) 녹화 재생과 window_xy 조정 | 보드 녹화 → 노트북 | vio11 105 s 정렬, 회전 손실 해결, 과적합 가능 | [`20261119_vio10_vio11_tuning`](20261119_vio10_vio11_tuning/) |
| 2026-11-20 | vio11 z 고정 / z=VIO 높이, 거르기 1·2·4 m 비교 | 보드 녹화 → 노트북 | z 고정 효과 없음 → z=VIO 높이 채택 | [`20261120_vio11_z_options`](20261120_vio11_z_options/) |
| 2026-11-20 | 야지 vio12·vio13 녹화: RTK FIX만 쓰기 재생, vio12 OAK 끊김 | 보드 녹화 → 노트북 | vio12 OAK 42 s 끊김, 두 녹화 모두 융합 출력 0 | [`20261120_vio12_vio13_rtkfix_only`](20261120_vio12_vio13_rtkfix_only/) |
| 2026-11-20 | vio13 기준 융합 후보 규칙 결정(거르기·정렬·yaw 고정·높이 VIO) + simple 모드 | 보드 녹화 → 노트북 | 후보 규칙 확정, 끝↔시작 0.50 m(VIO 9.9 m) | [`20261120_vio13_candidate_rule`](20261120_vio13_candidate_rule/) |
| 2026-11-21 | GNSS 비용 합치기(GPSCostXYZ)와 창 프레임 5/10 Hz 비교 | 보드 녹화 → 노트북 | XYZ 합치기 동등(중앙 0.015 m), 창 5→10 Hz 이득 작음 | [`20261121_gpscostxyz_keyframe_rate`](20261121_gpscostxyz_keyframe_rate/) |
| 2026-11-21 | VIO 끊김 주입(vio13 200~230 s) — 브리지 vs 스위치 vs OAK IMU 사전적분 | 보드 녹화 → 노트북 | ZED 브리지 발산, OAK 사전적분 끝 0.04~0.26 m | [`20261121_vio_cut_imu_preint`](20261121_vio_cut_imu_preint/) |
| 2026-11-22 | vio13 전체 구간 VIO+GNSS vs IMU 사전적분+GNSS 비교, 끝점↔시작점 xy | 보드 녹화 → 노트북 | 끝↔시작 xy: VIO 9.91 m, 융합 0.36~0.59 m | [`20261122_vio13_full_compare_closure`](20261122_vio13_full_compare_closure/) |
| 2026-11-24 | 발표용 위치추정 시나리오 시각화(vio13 결과) — 실험 아님 | 보드 녹화 → 노트북 | 시각화만(새 수치 없음) | [`20261124_vio13_scenario_visual`](20261124_vio13_scenario_visual/) |
