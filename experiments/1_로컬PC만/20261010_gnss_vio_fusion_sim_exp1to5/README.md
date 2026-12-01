# Ceres 외부 GNSS·VIO 융합기 시뮬레이션 실험 1~5

| 항목 | 내용 |
|---|---|
| 분류 | `1_로컬PC만` (로컬 PC만) |
| 날짜 | 2026-10-07~10-12 (실험은 10-10) (KST) |
| 언급한 기록 | GPT/Codex · 컴퓨터 파일 |
| 표시 | 기록 불일치(날짜 범위) → 해결 |

## 목적
Basalt/OpenVINS 출력에 Ceres 외부 융합을 붙였을 때 정확도·복귀 동작 확인.

## 어디서 · 어떤 데이터
노트북 Gazebo. GNSS는 GT에서 만든 모의값(RTK σ0.02 m, 일반 σ0.5 m, 3초 8 m 바이어스 등). 실물 GNSS 아님.

## 코드 판
당시 별도 `localization_ws` Ceres 융합기 → 10-12 팀 저장소 dev `419a0f1`로 반영(10-12판). 11월 Pi5 판과 다른 코드.

## 방법
### 실제 실행 이력(기록 기준)
실험1 직선·왕복, 실험2 GNSS 조건 16개, 실험3 저장 VIO 고정입력 28조건, 실험4 정지·VIO 재시작·복귀(직선 101.6 m / 원형 151.3 m / 2번 야지 순환), 실험5 Basalt 자연 출력 + GPS σ0.5 m + 바이어스 2회(200.66 m).

### 재현용 명령(이번에 실행하지 않음, 참고용)
(당시 localization_ws 기준. `localization_dev/GNSS_비교_실행.md`에 명령 기록, 이번 업로드 대상 아님)

## 결과 수치
- 실험1·2: Basalt RTK 모사 RMSE 약 0.03 m, 일반 GNSS 0.15~0.17 m
- 실험3: Basalt 자연 RTK 0.029~0.040 m, 일반 0.171~0.178 m. 일반 GNSS+VIO 드리프트+바이어스 복합은 실패(9.29 / 20.17 m)
- 실험4(직선 101.6 m): 인위 8 m VIO 오류 → 재시작 1회 → 복귀, 수평 RMSE Basalt 0.029 / OpenVINS 0.027 m
- 실험5: 200.66 m 완주, 융합 RMSE 0.275 m(원 VIO 1.777 m), 바이어스 뒤 GPS 재수용 지연 46.8 / 9.8 s
- OpenVINS는 재초기화 실패 사례 있음

## 결론 · 한계
모의 GNSS라 실물 성능이 아니다. 복합 조건 실패는 미해결로 남았다.

## 원자료 위치(업로드 안 함)
공유 `local/GNSS_VIO_융합/실험_1~실험_5`, `localization_dev/`(live_replay_check 20 GB 등)

## 이 폴더의 파일
작은 결과 파일만 복사했다(각 1 MB 미만). 원본은 그대로 두었다.

| 파일 | 원본 경로 | 비고 |
|---|---|---|
| `실험1_summary.json` | `localization_dev/results/experiment_1/summary.json` |  |

## 근거 기록
- log/GPS_융합/로그기록.md 3~30, 249~583행
- log/GPS_융합/빌드.md 104~160행
- localization_dev/GNSS_비교_실행.md

경로는 작성자 노트북 기준이다(`log/…`, `관련자료/…`는 프로젝트 폴더 안). 이 저장소에는 없다.
