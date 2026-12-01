# VIO 실패 감지(1단계)·자동 재시작 감시기 nomad_vio_supervisor(2단계) 시나리오 검사

| 항목 | 내용 |
|---|---|
| 분류 | `1_로컬PC만` (로컬 PC만) |
| 날짜 | 2026-11-11 (KST) |
| 언급한 기록 | GPT/Codex · Claude · 컴퓨터 파일 |
| 표시 | 기록 불일치(실행 위치) → 해결, 보드 합성 |

## 목적
Basalt 수치 실패를 `/basalt/health`로 알리고, 융합이 VIO_FAILED를 판단하고, 감시기가 Basalt만 재시작하는지.

## 어디서 · 어떤 데이터
노트북 Jazzy(격리 도메인) + Pi5 Humble(격리 도메인, 센서·모터 없이). 입력은 가짜 시나리오.

## 코드 판
`수정본_VIO감지_20261111`(basalt_ros 패치: upstream 1264f86 기준, nomad_localization, nomad_vio_supervisor). `vio_recovery_hold_s` 3.0→1.0.

## 방법
### 실제 실행 이력(기록 기준)
vio_failure_scenario, supervisor_scenario, 기존 fusion_scenario 실행.

### 재현용 명령(이번에 실행하지 않음, 참고용)
```
# 노트북, 격리 도메인 예시 (실제 명령은 근거 기록의 README 참고)
colcon build --packages-select nomad_localization nomad_vio_supervisor
```

## 결과 수치
- PC: vio_failure_scenario 9/9, supervisor_scenario 10/10, fusion_scenario 11/11
- Pi5: vio_failure_scenario 9/9, supervisor_scenario 10/10

## 결론 · 한계
시나리오 검사만. 실제 VIO에서의 동작은 `3_실제보드_실차/20261111_vio_supervisor_live_observation` 참고(1건 관찰).

## 원자료 위치(업로드 안 함)
Pi5 `~/nomad_ws/log/vio_health_stage1_20261111/`, `vio_supervisor_stage2_20261111/`(보드에만 있음, 보드 대조 안 함)

## 이 폴더의 파일
작은 결과 파일만 복사했다(각 1 MB 미만). 원본은 그대로 두었다.

| 파일 | 원본 경로 | 비고 |
|---|---|---|
| `수정본_VIO감지_README.md` | `관련자료/보드코드_읽기_20261111/수정본_VIO감지_20261111/README.md` |  |
| `VIO_자동복구_변경안.md` | `관련자료/보드코드_읽기_20261111/VIO_자동복구_변경안.md` |  |

## 근거 기록
- log/NOMAD_모듈통합_리팩토링/로그기록.md 2575~2609행
- 관련자료/보드코드_읽기_20261111/수정본_VIO감지_20261111/README.md

경로는 작성자 노트북 기준이다(`log/…`, `관련자료/…`는 프로젝트 폴더 안). 이 저장소에는 없다.
