# GNSS 소실 구간 시뮬레이션: 창 최적화(Opti) vs EKF vs Adaptive Q EKF

| 항목 | 내용 |
|---|---|
| 분류 | `1_로컬PC만` (로컬 PC만) |
| 날짜 | 2026-10-25~10-26 (KST) |
| 언급한 기록 | GPT/Codex · 컴퓨터 파일 |

## 목적
GNSS가 끊겼다 돌아올 때 융합 방식별 동작 비교.

## 어디서 · 어떤 데이터
노트북 Gazebo. 2번 맵 112.87 m(NO_FIX 60 s), 공장 9번 맵 119.54 m(NO_FIX 118 s).

## 코드 판
10월 Ceres 융합기 + `clear_gps_on_failure` 추가(미커밋 판), 별도 EKF.

## 방법
### 실제 실행 이력(기록 기준)
같은 bag 1배속 재생으로 방법만 바꿔 비교.

### 재현용 명령(이번에 실행하지 않음, 참고용)
(localization_dev/gnss_outage_20261025/README.md 참고)

## 결과 수치
- 공장 맵 전체 수평 RMSE: VIO 9.616 / Opti 7.183 / EKF 10.298 m
- 끝점: 15.251 / 0.213 / 16.722 m
- Adaptive Q EKF 복귀 후 RMSE 0.251 m
- 소실 중에는 모두 8 m대
- 2번 맵 소실 중 융합 2.195 m > VIO 1.331 m(융합이 더 나쁜 경우 있음)

## 결론 · 한계
시뮬레이션. 10-26 발표 HTML은 이 공장 실험 재생. 확률 구름 그림은 개념 표현.

## 원자료 위치(업로드 안 함)
공유 `local/GNSS_VIO_융합/GPS_소실_구간`(원본 bag 3.98 GiB), `localization_dev/gnss_outage_20261025`(67 MB)

## 이 폴더의 파일
작은 결과 파일만 복사했다(각 1 MB 미만). 원본은 그대로 두었다.

| 파일 | 원본 경로 | 비고 |
|---|---|---|
| `gnss_outage_README.md` | `localization_dev/gnss_outage_20261025/README.md` |  |
| `imu_validation.json` | `localization_dev/gnss_outage_20261025/imu_validation.json` |  |
| `imu_independent_check.json` | `localization_dev/gnss_outage_20261025/imu_independent_check.json` |  |

## 근거 기록
- log/GPS_융합/로그기록.md 3~14, 705~907행
- log/GNSS_VIO_발표/로그기록.md 3~11행

경로는 작성자 노트북 기준이다(`log/…`, `관련자료/…`는 프로젝트 폴더 안). 이 저장소에는 없다.
