# 융합 GNSS 드리프트 보정(drift_correction) 단위·합성 검사

| 항목 | 내용 |
|---|---|
| 분류 | `1_로컬PC만` (로컬 PC만) |
| 날짜 | 2026-11-13 (KST) |
| 언급한 기록 | Claude · 컴퓨터 파일 |
| 표시 | 보드 합성 |

## 목적
`gnss_drift.hpp`(적응 σ, xy·yaw 강건 맞춤)와 drift_correction 모드 동작 확인.

## 어디서 · 어떤 데이터
노트북 + Pi5 별도 작업공간. 가짜 VIO·GNSS.

## 코드 판
`수정본_GNSS_20261112/nomad_localization`(drift_correction 추가판 → Pi5 운영판 5dcc 계열)

## 방법
### 실제 실행 이력(기록 기준)
gnss_drift_test, drift_scenario, 기존 ctest·fusion_scenario.

### 재현용 명령(이번에 실행하지 않음, 참고용)
```
colcon test --packages-select nomad_localization
```

## 결과 수치
- gnss_drift_test 24/24, drift_scenario PC 3/3·Pi5 2/2, 기존 ctest 4/4, fusion_scenario 11 통과
- 합성: 2 m/s 110 m 뒤 yaw 오차 1° 미만, ENU 0.3~0.5 m

## 결론 · 한계
합성 결과. 실제 녹화 재생은 `2_보드녹화본_노트북재생/20261113_drift_correction_replay_1111` 참고. 이후 11-16에 drift_correction은 방향 미정렬 평행이동이라 무효로 판단됨.

## 원자료 위치(업로드 안 함)
없음

## 이 폴더의 파일
복사한 결과 파일 없음(위 원자료 위치 참고).

## 근거 기록
- log/NOMAD_모듈통합_리팩토링/로그기록.md 3189~3195행
- 관련자료/보드코드_읽기_20261111/수정본_GNSS_20261112/README.md 36~65행

경로는 작성자 노트북 기준이다(`log/…`, `관련자료/…`는 프로젝트 폴더 안). 이 저장소에는 없다.
