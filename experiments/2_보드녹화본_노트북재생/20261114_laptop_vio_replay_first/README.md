# 첫 노트북 VIO 재현(수업공간 주행1 녹화)

| 항목 | 내용 |
|---|---|
| 분류 | `2_보드녹화본_노트북재생` (보드 녹화본 → 노트북 재생) |
| 날짜 | 2026-11-14 (KST) |
| 언급한 기록 | Claude · 컴퓨터 파일 |

## 목적
보드 대신 노트북에서 같은 VIO를 재현할 수 있는지.

## 어디서 · 어떤 데이터
노트북. Jetson이 녹화한 bag(35~100 s 자른 판)의 OAK 3토픽 재생.

## 코드 판
노트북 basalt_ros + basalt 코어 f4686556, `run_vio_laptop.sh`(cf110d8, 이 저장소 `tools/laptop_replay/run_vio_laptop.sh`)

## 방법
### 실제 실행 이력(기록 기준)
ros2 bag play --clock + Basalt(공칭 보정).

### 재현용 명령(이번에 실행하지 않음, 참고용)
```
bash tools/laptop_replay/run_vio_laptop.sh <녹화 폴더>   # 노트북 전용
```

## 결과 수치
- odom 650개(Basalt VIO 10 Hz)
- 정지 중 흐름 5 mm, 경로 11.24 m(S자)
- z −0.36 m 하강

## 결론 · 한계
재현 자체는 됨. z 하강 원인은 다음 실험들(11-14 분석, 11-15 스윕)에서 다룸. run_vio_laptop.sh가 노드를 남기는 문제는 11-15에 발견.

## 원자료 위치(업로드 안 함)
공유 `NOMAD_센서녹화/20261114/171022_수업공간_주행1`(노트북엔 bag_trim_35-100s만)

## 이 폴더의 파일
작은 결과 파일만 복사했다(각 1 MB 미만). 원본은 그대로 두었다.

| 파일 | 원본 경로 | 비고 |
|---|---|---|
| `trajectory.png` | `/home/user/samba/shared/NOMAD_센서녹화/20261114/171022_수업공간_주행1/rosbag/20261114_171015_수업공간_주행1/vio_A_20261114_173235/trajectory.png` |  |
| `trajectory_tum.txt` | `/home/user/samba/shared/NOMAD_센서녹화/20261114/171022_수업공간_주행1/rosbag/20261114_171015_수업공간_주행1/vio_A_20261114_173235/trajectory_tum.txt` |  |

## 근거 기록
- log/NOMAD_모듈통합_리팩토링/로그기록.md 3727~3738행

경로는 작성자 노트북 기준이다(`log/…`, `관련자료/…`는 프로젝트 폴더 안). 이 저장소에는 없다.
