# GUI 수신 종류·수신기 수에 따른 VIO 지연 실측

| 항목 | 내용 |
|---|---|
| 분류 | `3_실제보드_실차` (실제 보드·실차) |
| 날짜 | 2026-11-07 (KST) |
| 언급한 기록 | GPT/Codex · 컴퓨터 파일 |

## 목적
GUI가 원본 영상을 중복 수신하면 VIO가 늦어지는지.

## 어디서 · 어떤 데이터
실제 보드(Jetson→Pi5 직결 eth0) + GUI 2곳, 정지 단회.

## 코드 판
공유 GUI laptop_monitor(당시), 분석 analyze_*.py·run_matrix.py(노트북)

## 방법
### 실제 실행 이력(기록 기준)
GUI 2곳 전체 수신 vs 수신 제거 비교.

### 재현용 명령(이번에 실행하지 않음, 참고용)
(당시 run_matrix.py, 업로드 대상 아님)

## 결과 수치
- 중복 수신: LAN 97.23 Mbps, VIO 지연 1.045 s, 위치 READY 1.30%, 지도 정지 재현
- 수신 제거: VIO 지연 0.142 s, 지도 복구

## 결론 · 한계
GNSS fix 없음, VIO_ONLY 정지 단회 시험. 이후 Pi5 추적 영상 중복 구독 제거.

## 원자료 위치(업로드 안 함)
`관련자료/GUI_수신부하_실험_20261107/results/20261107_163734`(21 MB, JSONL·Basalt 로그)

## 이 폴더의 파일
작은 결과 파일만 복사했다(각 1 MB 미만). 원본은 그대로 두었다.

| 파일 | 원본 경로 | 비고 |
|---|---|---|
| `당시_README.md` | `관련자료/GUI_수신부하_실험_20261107/README.md` |  |
| `시험결과.md` | `관련자료/GUI_수신부하_실험_20261107/results/20261107_163734/시험결과.md` |  |
| `pi_summary.csv` | `관련자료/GUI_수신부하_실험_20261107/results/20261107_163734/pi_summary.csv` |  |
| `basalt_log_summary.csv` | `관련자료/GUI_수신부하_실험_20261107/results/20261107_163734/basalt_log_summary.csv` |  |
| `observer_load_timeline.png` | `관련자료/GUI_수신부하_실험_20261107/results/20261107_163734/observer_load_timeline.png` |  |
| `jetson_summary.json` | `관련자료/GUI_수신부하_실험_20261107/results/20261107_163734/jetson_analysis/jetson_summary.json` |  |

## 근거 기록
- log/NOMAD_모듈통합_리팩토링/로그기록.md 1329~1421행
- log/색인.md 279~285행

경로는 작성자 노트북 기준이다(`log/…`, `관련자료/…`는 프로젝트 폴더 안). 이 저장소에는 없다.
