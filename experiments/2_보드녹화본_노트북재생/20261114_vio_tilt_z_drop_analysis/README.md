# VIO 자세 편향·z 하강 원인 분석(수업공간 주행1)

| 항목 | 내용 |
|---|---|
| 분류 | `2_보드녹화본_노트북재생` (보드 녹화본 → 노트북 재생) |
| 날짜 | 2026-11-14 (KST) |
| 언급한 기록 | GPT/Codex · 컴퓨터 파일 |

## 목적
VIO가 기울기를 틀리게 잡는지, z가 왜 내려가는지.

## 어디서 · 어떤 데이터
노트북. 같은 녹화의 IMU 2개(OAK·ZED), 바닥 평면, Basalt 자세 비교.

## 코드 판
분석 스크립트(결과 폴더 안, 업로드 대상 아님)

## 방법
### 실제 실행 이력(기록 기준)
중력 방향 비교, CAD·보정 대 데이터 장착각(hw_check) 비교.

### 재현용 명령(이번에 실행하지 않음, 참고용)
(재현 명령 기록 없음)

## 결과 수치
- VIO roll/pitch는 중력과 약 1° 안에서 맞음
- 진짜 문제는 거리 비례 z 하강 −0.355 m(약 −1.8°, R² 0.98)
- OAK 7.5° 숙임(CAD 4°)

## 결론 · 한계
앞서 쓴 '자세 3.5~5° 편향' 추정은 틀렸다고 정정됨. 원인은 이 시점 미확정 → 11-15 pitch 스윕.

## 원자료 위치(업로드 안 함)
같은 녹화 폴더(vio_tilt_check 3.0 MB, hw_check 420 KB)

## 이 폴더의 파일
작은 결과 파일만 복사했다(각 1 MB 미만). 원본은 그대로 두었다.

| 파일 | 원본 경로 | 비고 |
|---|---|---|
| `floor_vs_imu_gravity.csv` | `/home/user/samba/shared/NOMAD_센서녹화/20261114/171022_수업공간_주행1/rosbag/20261114_171015_수업공간_주행1/vio_tilt_check/calib_config/floor_vs_imu_gravity.csv` |  |
| `basalt_tilt_vs_accel_tilt.txt` | `/home/user/samba/shared/NOMAD_센서녹화/20261114/171022_수업공간_주행1/rosbag/20261114_171015_수업공간_주행1/vio_tilt_check/calib_config/basalt_tilt_vs_accel_tilt.txt` |  |
| `analyze_out.txt` | `/home/user/samba/shared/NOMAD_센서녹화/20261114/171022_수업공간_주행1/rosbag/20261114_171015_수업공간_주행1/vio_tilt_check/estimator_env/analyze_out.txt` |  |

## 근거 기록
- log/NOMAD_모듈통합_리팩토링/로그기록.md 3788~3797, 3835~3844행
- log/색인.md 8행

경로는 작성자 노트북 기준이다(`log/…`, `관련자료/…`는 프로젝트 폴더 안). 이 저장소에는 없다.
