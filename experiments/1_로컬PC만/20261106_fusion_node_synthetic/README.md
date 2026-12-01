# 독립 C++ 융합기(GNSS/VIO/ZED) 합성 시나리오 검사 + 공용 위치 출력 검사

| 항목 | 내용 |
|---|---|
| 분류 | `1_로컬PC만` (로컬 PC만) |
| 날짜 | 2026-11-06 (KST) |
| 언급한 기록 | GPT/Codex · 컴퓨터 파일 |
| 표시 | 기록 불일치(실행 위치) → 해결, 보드 합성 |

## 목적
새 융합기의 모드 전환·거부·출력 형태가 계약대로 동작하는지.

## 어디서 · 어떤 데이터
노트북 Jazzy와 Pi5 native Humble 양쪽. **입력은 모두 합성 발행기**(실센서 없음).

## 코드 판
nomad_localization 11-06판(fusion_node SHA 3161deac…), `fusion_independent.yaml`. 이후 운영판(5dcc)·시험판(844e)·노트북판(e19a)과 다른 판.

## 방법
### 실제 실행 이력(기록 기준)
합성 10시나리오(initial_zero/initial_mag/gnss_only/late_gnss/gnss_correction/rejection/lifecycle/low_rate_vio/initial_raw_yaw/corrected_fallback), 공용 출력 4시나리오.

### 재현용 명령(이번에 실행하지 않음, 참고용)
(당시 `관련자료/GNSS_VIO_융합_20261106/run_public_checks.sh`. 이번 업로드 src 판과 다를 수 있음)

## 결과 수치
- Pi5: 10시나리오 127검사 모두 PASS, 최대 출력 간격 0.050 s(시작 1초 제외)
- Pi5: 공용 출력 4시나리오 58검사 PASS
- 장착값 미확인이라 공용 출력 기본 WAITING

## 결론 · 한계
합성 입력이라 실제 정확도·센서 수신 성능 평가가 아니다(physical_accuracy_validated=false).

## 원자료 위치(업로드 안 함)
없음(합성). 배포 묶음 tar.gz는 업로드 안 함

## 이 폴더의 파일
작은 결과 파일만 복사했다(각 1 MB 미만). 원본은 그대로 두었다.

| 파일 | 원본 경로 | 비고 |
|---|---|---|
| `당시_README.md` | `관련자료/GNSS_VIO_융합_20261106/README.md` |  |
| `initial_zero.json` | `관련자료/GNSS_VIO_융합_20261106/test_results/initial_zero.json` |  |
| `initial_mag.json` | `관련자료/GNSS_VIO_융합_20261106/test_results/initial_mag.json` |  |
| `gnss_only.json` | `관련자료/GNSS_VIO_융합_20261106/test_results/gnss_only.json` |  |
| `late_gnss.json` | `관련자료/GNSS_VIO_융합_20261106/test_results/late_gnss.json` |  |
| `gnss_correction.json` | `관련자료/GNSS_VIO_융합_20261106/test_results/gnss_correction.json` |  |
| `rejection.json` | `관련자료/GNSS_VIO_융합_20261106/test_results/rejection.json` |  |
| `lifecycle.json` | `관련자료/GNSS_VIO_융합_20261106/test_results/lifecycle.json` |  |
| `low_rate_vio.json` | `관련자료/GNSS_VIO_융합_20261106/test_results/low_rate_vio.json` |  |
| `initial_raw_yaw.json` | `관련자료/GNSS_VIO_융합_20261106/test_results/initial_raw_yaw.json` |  |
| `corrected_fallback.json` | `관련자료/GNSS_VIO_융합_20261106/test_results/corrected_fallback.json` |  |

## 근거 기록
- log/NOMAD_모듈통합_리팩토링/로그기록.md 885~1005행
- 관련자료/GNSS_VIO_융합_20261106/README.md

경로는 작성자 노트북 기준이다(`log/…`, `관련자료/…`는 프로젝트 폴더 안). 이 저장소에는 없다.
