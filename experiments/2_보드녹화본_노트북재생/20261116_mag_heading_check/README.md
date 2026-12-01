# ZED 지자계 → OAK IMU 축 회전 계산과 지자계 방위 확인

| 항목 | 내용 |
|---|---|
| 분류 | `2_보드녹화본_노트북재생` (보드 녹화본 → 노트북 재생) |
| 날짜 | 2026-11-16 (KST) |
| 언급한 기록 | GPT/Codex · Claude · 컴퓨터 파일 |

## 목적
지자계로 초기·주행 중 방향을 잡을 수 있는지.

## 어디서 · 어떤 데이터
노트북. gnss실험 녹화(+ 야지 11-16 녹화로 방위 비교).

## 코드 판
mag_check 스크립트(extract/rot/mag/analyze/plot.py, 결과 폴더 안)

## 방법
### 실제 실행 이력(기록 기준)
보정 파일 체인으로 회전 계산, 정지 중력 검사, 같은 자리 정지 구간 방위 비교.

### 재현용 명령(이번에 실행하지 않음, 참고용)
```
source /opt/ros/jazzy/setup.bash
python3 extract.py; python3 rot.py; python3 mag.py; python3 analyze.py; python3 plot.py
```

## 결과 수치
- R_oakimu←zedimu wxyz [0.54396, −0.44602, 0.46191, 0.54020], 정지 중력 오차 0.10°/0.03°
- 지자계 크기 0.39~1.6 µT(지구장의 약 1/100) — 원인 미확인
- 실내 주행 중 방위 661° 회전 → 실내 방향 보정 불가
- 같은 자리 정지 비교: 지자계 +6.07°, VIO +5.82° → 끝 시점 VIO 회전 약 6° 독립 확인

## 결론 · 한계
지자계 단위 문제 미해결. 야지(실외)에서는 경사2 +9.8°, 직진 +1.5° 차(편각 −8.5°는 가정값).

## 원자료 위치(업로드 안 함)
같은 녹화 폴더 `mag_check_20261116`(*.npz 6 MB 제외)

## 이 폴더의 파일
작은 결과 파일만 복사했다(각 1 MB 미만). 원본은 그대로 두었다.

| 파일 | 원본 경로 | 비고 |
|---|---|---|
| `summary.md` | `/home/user/samba/shared/NOMAD_센서녹화/20261115/210543_gnss실험/rosbag/20261115_210536_gnss실험/mag_check_20261116/summary.md` |  |
| `timeseries.png` | `/home/user/samba/shared/NOMAD_센서녹화/20261115/210543_gnss실험/rosbag/20261115_210536_gnss실험/mag_check_20261116/timeseries.png` |  |
| `tilt_check.md` | `/home/user/samba/shared/NOMAD_센서녹화/20261115/210543_gnss실험/rosbag/20261115_210536_gnss실험/mag_check_20261116/tilt_check.md` |  |

## 근거 기록
- log/NOMAD_모듈통합_리팩토링/로그기록.md 4309~4318행
- Claude 세션 d8470359 요약(11-16)

경로는 작성자 노트북 기준이다(`log/…`, `관련자료/…`는 프로젝트 폴더 안). 이 저장소에는 없다.
