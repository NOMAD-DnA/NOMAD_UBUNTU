# vio13 전체 구간 VIO+GNSS vs IMU 사전적분+GNSS 비교, 끝점↔시작점 xy

| 항목 | 내용 |
|---|---|
| 분류 | `2_보드녹화본_노트북재생` (보드 녹화본 → 노트북 재생) |
| 날짜 | 2026-11-22 (KST) |
| 언급한 기록 | GPT/Codex · Claude · 컴퓨터 파일 |

## 목적
VIO를 계속 쓰는 것과 IMU 사전적분으로 버티는 것의 차이, 최종 지표 정하기.

## 어디서 · 어떤 데이터
노트북. vio13 재생.

## 코드 판
노트북 포크 최신(e19a1ad3, 보드 미반영)

## 방법
### 실제 실행 이력(기록 기준)
A(끊김 없음) / MULTI(30 s × 5 끊김) / FULL(60 s 뒤 VIO 전부 제거) / CUT30, 60 s 뒤 GNSS를 하나 건너 하나 빼서 평가.

### 재현용 명령(이번에 실행하지 않음, 참고용)
```
bash tools/laptop_replay/vio_pi5/run_fusion_only_replay.sh <vio13> <FULLCMP 입력> ...
```

## 결과 수치
- 빠진 GNSS 잔차 중앙/90%/최대: A 1.62/12.48/24.40 m, MULTI 0.89/13.32/19.43 m, FULL 0.33/1.39/4.26 m(대신 출력 점프 214회)
- 끝↔시작 xy: VIO 단독 9.91 m, A 0.47 m, CUT30 0.41 m, MULTI 0.36 m, FULL 0.59 m, SW_G 0.51 m
- IMU 적분만: 28.8 km 발산

## 결론 · 한계
왕복 주행이라 끝↔시작 xy를 최종 지표로 씀. GNSS는 RTK_FIXED 0이라 정답이 아님. A가 240~330 s에 벌어진 원인(거르기가 GNSS 거절)은 추정.

## 원자료 위치(업로드 안 함)
공유 `NOMAD_센서녹화/20261120/131757_vio13/fusion_replay_20261122_FULLCMP_*`

## 이 폴더의 파일
작은 결과 파일만 복사했다(각 1 MB 미만). 원본은 그대로 두었다.

| 파일 | 원본 경로 | 비고 |
|---|---|---|
| `vio13_전체비교_VIOvsIMU사전적분.json` | `/home/user/samba/shared/NOMAD_센서녹화/20261120/131757_vio13/rosbag/20261120_131750_vio13/analysis_20261120/vio13_전체비교_VIOvsIMU사전적분.json` |  |
| `vio13_전체비교_VIOvsIMU사전적분.png` | `/home/user/samba/shared/NOMAD_센서녹화/20261120/131757_vio13/rosbag/20261120_131750_vio13/analysis_20261120/vio13_전체비교_VIOvsIMU사전적분.png` |  |
| `vio13_끝점시작점_xy_전체후보.json` | `/home/user/samba/shared/NOMAD_센서녹화/20261120/131757_vio13/rosbag/20261120_131750_vio13/analysis_20261120/vio13_끝점시작점_xy_전체후보.json` |  |
| `vio13_끝점시작점_xy_전체후보.png` | `/home/user/samba/shared/NOMAD_센서녹화/20261120/131757_vio13/rosbag/20261120_131750_vio13/analysis_20261120/vio13_끝점시작점_xy_전체후보.png` |  |
| `res_final_1_vio_gnss.png` | `/home/user/samba/shared/NOMAD_센서녹화/20261120/131757_vio13/rosbag/20261120_131750_vio13/analysis_20261120/res_final_1_vio_gnss.png` |  |
| `res_final_2_cut_imu_gnss.png` | `/home/user/samba/shared/NOMAD_센서녹화/20261120/131757_vio13/rosbag/20261120_131750_vio13/analysis_20261120/res_final_2_cut_imu_gnss.png` |  |
| `FULLCMP_A_all_README.txt` | `/home/user/samba/shared/NOMAD_센서녹화/20261120/131757_vio13/rosbag/20261120_131750_vio13/fusion_replay_20261122_FULLCMP_A_all/README.txt` |  |

## 근거 기록
- log/NOMAD_모듈통합_리팩토링/로그기록.md 5300~5340, 5405~5410행
- Claude 세션 d8470359 요약(11-22)

경로는 작성자 노트북 기준이다(`log/…`, `관련자료/…`는 프로젝트 폴더 안). 이 저장소에는 없다.
