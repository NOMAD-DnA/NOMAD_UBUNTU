# GNSS 비용 합치기(GPSCostXYZ)와 창 프레임 5/10 Hz 비교

| 항목 | 내용 |
|---|---|
| 분류 | `2_보드녹화본_노트북재생` (보드 녹화본 → 노트북 재생) |
| 날짜 | 2026-11-21 (KST) |
| 언급한 기록 | GPT/Codex · Claude · 컴퓨터 파일 |

## 목적
비용 구조를 단순화해도 결과가 같은지, 창 프레임을 늘리면 나아지는지.

## 어디서 · 어떤 데이터
노트북. vio13 RTKFIXONLY VIO 결과 재사용, 융합만 재생.

## 코드 판
`forks/gnss_windowxy_ws`(.windowxy_v25_rollback 이후), `windowxy_gps_xyz_cost:=true`

## 방법
### 실제 실행 이력(기록 기준)
G판 + XYZ 합치기 재생, 창 프레임 5 Hz vs 10 Hz 비교. 풀이 10 Hz 재생 1개(`…_SOLVE10`)와 창 프레임 10 Hz 재생 2개(`…_KF10`, `…_KF10_SIG141`)는 사용자 지시로 중단(결과 미사용, 로그 5165~5168행). 아래 수치는 로그 5174~5175행의 3개 동시 재생·실측 배율 값이다. 중단된 실행과의 관계(다시 돌린 것인지)는 미확인.

### 재현용 명령(이번에 실행하지 않음, 참고용)
```
bash tools/laptop_replay/vio_pi5/run_fusion_only_replay.sh <vio13> <VIO 결과> <G 인자> windowxy_gps_xyz_cost:=true
```

## 결과 수치
- XYZ 합치기: G와 궤적 차 중앙 0.015 m · 95% 0.05 m · 최대 0.18 m → 동등
- 창 프레임 5→10 Hz: 풀이 1회 1.45→2.52 ms(×1.74), 융합 노드 CPU 1.70→1.84%(노트북), 끝↔VIO 시작 0.66→0.59 m

## 결론 · 한계
문서 표기: 슬라이딩 윈도우 최적화 포즈는 Basalt 자세의 절반(5 Hz, 0.2 s 간격)으로 줄여 사용. 위치추정 주기 표기는 Basalt VIO 10 Hz · 최적화 10 Hz · 위치 출력 10 Hz · GNSS 1 Hz(코드 설정값은 그대로).

## 원자료 위치(업로드 안 함)
공유 `NOMAD_센서녹화/20261120/131757_vio13/fusion_only_20261121_*`

## 이 폴더의 파일
작은 결과 파일만 복사했다(각 1 MB 미만). 원본은 그대로 두었다.

| 파일 | 원본 경로 | 비고 |
|---|---|---|
| `vio13_GPSCostXYZ_비교.png` | `/home/user/samba/shared/NOMAD_센서녹화/20261120/131757_vio13/rosbag/20261120_131750_vio13/analysis_20261120/vio13_GPSCostXYZ_비교.png` |  |
| `vio13_창프레임_5vs10Hz.png` | `/home/user/samba/shared/NOMAD_센서녹화/20261120/131757_vio13/rosbag/20261120_131750_vio13/analysis_20261120/vio13_창프레임_5vs10Hz.png` |  |

## 근거 기록
- log/NOMAD_모듈통합_리팩토링/로그기록.md 5146~5176행

경로는 작성자 노트북 기준이다(`log/…`, `관련자료/…`는 프로젝트 폴더 안). 이 저장소에는 없다.
