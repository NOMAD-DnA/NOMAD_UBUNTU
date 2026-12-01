# VIO 6종 실시간 벤치마크(Gazebo bag 4코스 × 6종 = 24조건)

| 항목 | 내용 |
|---|---|
| 분류 | `1_로컬PC만` (로컬 PC만) |
| 날짜 | 2026-10-04 (KST) |
| 언급한 기록 | GPT/Codex · 컴퓨터 파일 |

## 목적
Basalt·VINS-Fusion·ORB-SLAM3·OpenVINS·ROVIO·Kimera 중 후보 VIO 선정.

## 어디서 · 어떤 데이터
노트북. Gazebo로 만든 bag을 센서 시간 실시간으로 재생. 실물 센서 아님.

## 코드 판
`benchmark_vio` 스크립트(당일), 외부 VIO 고정 커밋은 `source_versions.json`(이 폴더 사본). 루프 보정 끔.

## 방법
### 실제 실행 이력(기록 기준)
코스 4개(편도 58.9 m, 전진후진 왕복 122.1 m, 빠른 왕복 119.5 m, 순환 2바퀴 200.5 m)를 각 VIO에 입력, ATE·CPU·PSS 측정. 조건별 1회.

### 재현용 명령(이번에 실행하지 않음, 참고용)
(benchmark_vio 스크립트는 이번 업로드 대상 아님. 코스 bag은 공유 `local/알고리즘_테스트/0*_*/rosbag`)

## 결과 수치
- Basalt가 대부분 코스에서 ATE가 작음
- Basalt CPU 평균 161.5~213.9%(코어 1개=100%), PSS 약 94 MiB
- 코스별 전체 비교표는 이 폴더 `*_전체_비교표.csv`

## 결론 · 한계
이후 Basalt를 주 VIO로 고른 근거. 시뮬레이션이고 조건별 1회다.

## 원자료 위치(업로드 안 함)
`benchmark_vio/`(timing_cache 21 GB 등, 업로드 안 함), 공유 `local/알고리즘_테스트/`

## 이 폴더의 파일
작은 결과 파일만 복사했다(각 1 MB 미만). 원본은 그대로 두었다.

| 파일 | 원본 경로 | 비고 |
|---|---|---|
| `01_편도_전체_비교표.csv` | `benchmark_vio/results/benchmark_20261004_realtime/01_편도_58.9m/전체_비교표.csv` |  |
| `02_전진후진왕복_전체_비교표.csv` | `benchmark_vio/results/benchmark_20261004_realtime/02_전진후진_왕복_122.1m/전체_비교표.csv` |  |
| `03_빠른왕복_전체_비교표.csv` | `benchmark_vio/results/benchmark_20261004_realtime/03_빠른_왕복_119.5m/전체_비교표.csv` |  |
| `04_순환2바퀴_전체_비교표.csv` | `benchmark_vio/results/benchmark_20261004_realtime/04_순환_2바퀴_200.5m/전체_비교표.csv` |  |
| `hardware.json` | `benchmark_vio/results/benchmark_20261004_realtime/hardware.json` |  |
| `source_versions.json` | `benchmark_vio/source_versions.json` |  |

## 근거 기록
- log/VIO_벤치마크/로그기록.md 99~126, 179~182행
- log/Basalt/로그기록.md 8~45행
- log/색인.md 387행

경로는 작성자 노트북 기준이다(`log/…`, `관련자료/…`는 프로젝트 폴더 안). 이 저장소에는 없다.
