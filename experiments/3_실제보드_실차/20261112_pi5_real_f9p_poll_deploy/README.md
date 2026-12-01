# Pi5에서 실제 F9P 응답 확인 + C++ GNSS·drift_correction 보드 반영

| 항목 | 내용 |
|---|---|
| 분류 | `3_실제보드_실차` (실제 보드·실차) |
| 날짜 | 2026-11-12~11-13 (KST) |
| 언급한 기록 | GPT/Codex · Claude · 컴퓨터 파일 |

## 목적
새 C++ 수신기가 실제 수신기와 통신하는지, 운영 반영.

## 어디서 · 어떤 데이터
Pi5 격리 도메인(실내), 실제 F9P.

## 코드 판
nomad_gnss 수정본, 설치 후 Pi5 fusion_independent.yaml sha 46d1ff9f…, 운영 fusion_node 5dcc1791

## 방법
### 실제 실행 이력(기록 기준)
NAV-PVT/DOP/SAT poll 25 s, 이후 `~/nomad_ws`에 설치·기동 확인.

### 재현용 명령(이번에 실행하지 않음, 참고용)
```
# Pi5
bash scripts/pi5/run_gnss.sh
bash scripts/pi5/run_fusion.sh
```

## 결과 수치
- NAV-PVT 19 · DOP 19 · SAT 19 응답
- 실내라 위성 0·UTC 미확정 → 위치·C/N0 미확인
- 설치 후 run_gnss/run_fusion 오류 없이 기동, /fusion/status gnss_fusion_mode=drift_correction

## 결론 · 한계
실외 주행 검증은 그때 안 됨. 보드 최종 fusion yaml(928ed33a)은 노트북에 사본 없음.

## 원자료 위치(업로드 안 함)
Pi5 `~/nomad_gnss_cpp_ws/log/real_f9p_*`, `~/nomad_ws/log/gnss_drift_deploy_20261113/`(보드)

## 이 폴더의 파일
복사한 결과 파일 없음(위 원자료 위치 참고).

## 근거 기록
- log/NOMAD_모듈통합_리팩토링/로그기록.md 3161~3168, 3196~3204행

경로는 작성자 노트북 기준이다(`log/…`, `관련자료/…`는 프로젝트 폴더 안). 이 저장소에는 없다.
