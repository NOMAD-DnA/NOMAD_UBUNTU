# GNSS 수신기 C++ 재작성(nomad_gnss, RTK 중계) 검사 — 가짜 F9P

| 항목 | 내용 |
|---|---|
| 분류 | `1_로컬PC만` (로컬 PC만) |
| 날짜 | 2026-11-12 (KST) |
| 언급한 기록 | GPT/Codex · Claude · 컴퓨터 파일 |
| 표시 | 보드 합성 |

## 목적
UBX 해석·NTRIP·RTCM·제어 소켓 동작 확인.

## 어디서 · 어떤 데이터
노트북 + Pi5 별도 작업공간. 입력은 가짜 F9P(pty)·가짜 NTRIP 서버.

## 코드 판
`수정본_GNSS_20261112/nomad_gnss`, `nomad_gnss_msgs`

## 방법
### 실제 실행 이력(기록 기준)
test_ubx, test_rtk, receiver_scenario.

### 재현용 명령(이번에 실행하지 않음, 참고용)
```
colcon build --packages-select nomad_gnss_msgs nomad_gnss
colcon test --packages-select nomad_gnss
```

## 결과 수치
- test_ubx 14/14, test_rtk 62/62, receiver_scenario 12/12(PC·Pi5 같음), 경고 0

## 결론 · 한계
합성 입력. 실제 F9P 응답은 `3_실제보드_실차/20261112_pi5_real_f9p_poll_deploy`.

## 원자료 위치(업로드 안 함)
없음

## 이 폴더의 파일
작은 결과 파일만 복사했다(각 1 MB 미만). 원본은 그대로 두었다.

| 파일 | 원본 경로 | 비고 |
|---|---|---|
| `수정본_GNSS_README.md` | `관련자료/보드코드_읽기_20261111/수정본_GNSS_20261112/README.md` |  |
| `GNSS융합_설계_조사.md` | `관련자료/보드코드_읽기_20261111/GNSS융합_설계_20261112/조사.md` |  |

## 근거 기록
- log/NOMAD_모듈통합_리팩토링/로그기록.md 3128~3168행
- 관련자료/보드코드_읽기_20261111/수정본_GNSS_20261112/README.md 20~33행

경로는 작성자 노트북 기준이다(`log/…`, `관련자료/…`는 프로젝트 폴더 안). 이 저장소에는 없다.

표기: 복사한 원 기록의 융합·공용 위치·풀이 주기 표기는 문서 표기 규칙에 맞춰 위치 출력 10 Hz·최적화 10 Hz로 고쳐 적었다. 코드 설정값(`publish_hz`, `solve_hz`)은 바꾸지 않았다.
