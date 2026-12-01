# VIO 끊김 모의(경사2 녹화 영상 구간 삭제) — 당시 구성 그대로

| 항목 | 내용 |
|---|---|
| 분류 | `2_보드녹화본_노트북재생` (보드 녹화본 → 노트북 재생) |
| 날짜 | 2026-11-17 (KST) |
| 언급한 기록 | GPT/Codex · Claude · 컴퓨터 파일 |

## 목적
실제 VIO 추적 상실이 생기면 health·감시기·융합이 어떻게 되는지.

## 어디서 · 어떤 데이터
노트북. 경사2 녹화 사본에서 OAK 영상 40~60 s, 98~106 s를 sqlite로 삭제.

## 코드 판
`forks/vio_pi5_ws` run_fusion_replay_pi5.sh, gnss_windowxy_ws v5

## 방법
### 실제 실행 이력(기록 기준)
영상 지운 사본 2개를 재생.

### 재현용 명령(이번에 실행하지 않음, 참고용)
```
bash tools/laptop_replay/vio_pi5/run_fusion_replay_pi5.sh <camcut 사본> ...
```

## 결과 수치
- 영상 끊김 동안 health 정상 → supervisor 재시작 0
- 복귀 때 201 m / 23 m 점프 후 발산
- 융합 re-anchor 18→516, GNSS 보정 안 됨

## 결론 · 한계
당시 구성으로는 VIO 끊김 뒤 융합 불가 → guard·잇기 개발로 이어짐.

## 원자료 위치(업로드 안 함)
공유 `NOMAD_센서녹화/20261116_140734_경사2_course_camcut_40_60`, `_98_106`(각 2.2 GB)

## 이 폴더의 파일
작은 결과 파일만 복사했다(각 1 MB 미만). 원본은 그대로 두었다.

| 파일 | 원본 경로 | 비고 |
|---|---|---|
| `camcut_방법1_40_60.png` | `/home/user/samba/shared/NOMAD_센서녹화/initial_yaw_compare_20261117/camcut/camcut_방법1_40_60.png` |  |
| `camcut_방법2_98_106.png` | `/home/user/samba/shared/NOMAD_센서녹화/initial_yaw_compare_20261117/camcut/camcut_방법2_98_106.png` |  |

## 근거 기록
- log/NOMAD_모듈통합_리팩토링/로그기록.md 4563~4572행

경로는 작성자 노트북 기준이다(`log/…`, `관련자료/…`는 프로젝트 폴더 안). 이 저장소에는 없다.
