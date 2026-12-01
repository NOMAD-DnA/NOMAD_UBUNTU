# Pi5 시험판 융합기(window_xy v3) 설치·운영 중 전환 시험 + VIO 시험기(서브 GUI)

| 항목 | 내용 |
|---|---|
| 분류 | `3_실제보드_실차` (실제 보드·실차) |
| 날짜 | 2026-11-16~11-17 (KST) |
| 언급한 기록 | GPT/Codex · Claude · 컴퓨터 파일 |

## 목적
운영판을 건드리지 않고 시험판으로 바꿔 끼울 수 있는지.

## 어디서 · 어떤 데이터
Pi5 별도 폴더 `~/nomad_fusion_test_ws`(차 정지 상태).

## 코드 판
pi5_fusion_test_kit fusion_node 844ef2c5(이 저장소 `src/pi5_fusion_test_kit`), build_on_pi5.sh가 보드 fusion_node 5dcc1791 확인

## 방법
### 실제 실행 이력(기록 기준)
fusion_test_swap.sh on/off, test_local_install, 노트북 결과 bag을 RelayServer로 흘려 화면 확인.

### 재현용 명령(이번에 실행하지 않음, 참고용)
```
# 노트북 GUI 쪽 스크립트 (tools/laptop_viewer/tester)
bash tools/laptop_viewer/tester/pi5_fusion_on.sh
bash tools/laptop_viewer/tester/pi5_fusion_status.sh
bash tools/laptop_viewer/tester/pi5_fusion_off.sh
```

## 결과 수치
- 원래(drift_correction) → 시험판(window_xy) → 원래 인자로 복귀, fusion.pid 갱신 정상
- test_local_install 11/11
- 스왑 스크립트 버그 2개(도메인 42로 뜸, ';;' 문법) 수정

## 결론 · 한계
실차 성능은 이후 녹화로 평가. vio_tester FIX_NAMES 라벨 버그(해 종류 2를 RTK로 표시)는 당시 미수정.

## 원자료 위치(업로드 안 함)
없음(상태 확인)

## 이 폴더의 파일
복사한 결과 파일 없음(위 원자료 위치 참고).

## 근거 기록
- log/NOMAD_모듈통합_리팩토링/로그기록.md 4442~4475행
- Claude 세션 d8470359(11-17 00:02~00:24 KST)

경로는 작성자 노트북 기준이다(`log/…`, `관련자료/…`는 프로젝트 폴더 안). 이 저장소에는 없다.
