# 카메라–IMU pitch 스윕 재생(평지 z 하강 원인)

| 항목 | 내용 |
|---|---|
| 분류 | `2_보드녹화본_노트북재생` (보드 녹화본 → 노트북 재생) |
| 날짜 | 2026-11-15 (KST) |
| 언급한 기록 | GPT/Codex · Claude · 컴퓨터 파일 |
| 표시 | 기록 불일치(실행 횟수 표현) → 해결 |

## 목적
T_imu_cam의 pitch만 바꾸면 z 하강이 사라지는지.

## 어디서 · 어떤 데이터
노트북. 실내_플래닝_시나리오 녹화(145 s, 수평 34.6 m 평지). 보드 접속·Pi5 보정 변경 없음.

## 코드 판
`vio_sweep_20261115/tools`(make_case.py, run_case.sh, sweep.sh, analyze_odom.py, summarize.py — 결과 폴더 안, 업로드 대상 아님)

## 방법
### 실제 실행 이력(기록 기준)
θ = −3, −2.3, −2, −1, 0, +1, +2, +2.3, +3°(9개 각도) + 0° 반복 2회 + IMU 100 Hz 2판. `R_imu_cam' = R_imu_cam · Rx(θ)`, +θ는 카메라가 위를 보는 방향.

### 재현용 명령(이번에 실행하지 않음, 참고용)
```
# 노트북 전용 (당시 실제 명령 형식)
python3 tools/make_case.py <세션> case_<이름> <θ> [imu_rate] [bag]
bash tools/run_case.sh case_<이름> bag 1.0 <도메인>
python3 tools/analyze_odom.py <vio_A 폴더> existing_190145
python3 tools/summarize.py vio_sweep_20261115
```

## 결과 수치
- z 기울기 = +1.38·θ − 3.43 cm/m → +2.49°에서 0
- 0° 반복 3회 차이 ±0.05 cm/m
- 수평 거리·방향은 ±3° 안에서 실행 간 변동 수준
- IMU 100 Hz 솎음은 영향 없음(−3.37 cm/m)

## 결론 · 한계
녹화 1개 결과 → 11-16 녹화 3개로 재확인. 1차 스윕 10회는 남은 프론트엔드 노드 때문에 무효(삭제 않고 invalid 폴더로 이동).

## 원자료 위치(업로드 안 함)
공유 `NOMAD_센서녹화/20261115/174745_실내_플래닝_시나리오`(5.8 GB, 결과 폴더 3.5 GB는 odom bag 포함)

## 이 폴더의 파일
작은 결과 파일만 복사했다(각 1 MB 미만). 원본은 그대로 두었다.

| 파일 | 원본 경로 | 비고 |
|---|---|---|
| `summary.md` | `/home/user/samba/shared/NOMAD_센서녹화/20261115/174745_실내_플래닝_시나리오/rosbag/20261115_174737_실내_플래닝_시나리오/vio_sweep_20261115/summary.md` |  |
| `summary.json` | `/home/user/samba/shared/NOMAD_센서녹화/20261115/174745_실내_플래닝_시나리오/rosbag/20261115_174737_실내_플래닝_시나리오/vio_sweep_20261115/summary.json` |  |
| `fig_z_vs_distance.png` | `/home/user/samba/shared/NOMAD_센서녹화/20261115/174745_실내_플래닝_시나리오/rosbag/20261115_174737_실내_플래닝_시나리오/vio_sweep_20261115/fig_z_vs_distance.png` |  |
| `fig_slope_vs_pitch.png` | `/home/user/samba/shared/NOMAD_센서녹화/20261115/174745_실내_플래닝_시나리오/rosbag/20261115_174737_실내_플래닝_시나리오/vio_sweep_20261115/fig_slope_vs_pitch.png` |  |
| `fig_xy.png` | `/home/user/samba/shared/NOMAD_센서녹화/20261115/174745_실내_플래닝_시나리오/rosbag/20261115_174737_실내_플래닝_시나리오/vio_sweep_20261115/fig_xy.png` |  |

## 근거 기록
- log/NOMAD_모듈통합_리팩토링/로그기록.md 4261~4294행
- log/색인.md 5행
- Claude 세션 34fc63cf(11-15)

경로는 작성자 노트북 기준이다(`log/…`, `관련자료/…`는 프로젝트 폴더 안). 이 저장소에는 없다.
