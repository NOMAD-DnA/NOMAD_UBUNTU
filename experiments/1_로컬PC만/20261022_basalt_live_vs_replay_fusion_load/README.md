# Basalt 라이브 vs 같은 입력 재생, 융합 부하 비교 + 큰 오차 원인(풀 시야 가림)

| 항목 | 내용 |
|---|---|
| 분류 | `1_로컬PC만` (로컬 PC만) |
| 날짜 | 2026-10-22 (KST) |
| 언급한 기록 | GPT/Codex |
| 표시 | 단일 기록(GPT) |

## 목적
라이브와 재생 결과가 같은지, 융합기를 붙이면 부하·정확도가 어떻게 되는지.

## 어디서 · 어떤 데이터
노트북 Gazebo(2번 맵 200 m). 실물 아님.

## 코드 판
`localization_dev/live_replay_check` 스크립트(업로드 대상 아님), 10월 Ceres 융합기.

## 방법
### 실제 실행 이력(기록 기준)
라이브 녹화 후 같은 bag으로 VIO 단독 / VIO+GNSS 융합 재생. 이전 큰 오차 회차는 키 큰 풀을 지운 맵으로 대조.

### 재현용 명령(이번에 실행하지 않음, 참고용)
(live_replay_check/README.md 참고, 이번 업로드 대상 아님)

## 결과 수치
- ATE: 라이브 VIO 0.1746 m, 단독 재생 0.1746 m, 융합 0.1884 m(이번엔 융합이 약간 나쁨)
- 융합 추가 CPU 약 56%(코어 1개=100%), solve 중앙 1.46 ms
- 큰 오차 원인: 풀 시야 가림으로 특징 소실(풀 제거 시 사라짐). 앞선 초기화·CPU 원인 주장은 정정

## 결론 · 한계
재생이 라이브와 같은 결과를 낸다는 근거. 시뮬레이션 1회.

## 원자료 위치(업로드 안 함)
`localization_dev/live_replay_check`(20 GB, 센서 bag 6.7 GiB 포함)

## 이 폴더의 파일
작은 결과 파일만 복사했다(각 1 MB 미만). 원본은 그대로 두었다.

| 파일 | 원본 경로 | 비고 |
|---|---|---|
| `live_replay_check_README.md` | `localization_dev/live_replay_check/README.md` |  |
| `failure_diagnosis_README.md` | `localization_dev/failure_diagnosis/README.md` |  |

## 근거 기록
- log/GPS_융합/로그기록.md 640~666행

경로는 작성자 노트북 기준이다(`log/…`, `관련자료/…`는 프로젝트 폴더 안). 이 저장소에는 없다.
