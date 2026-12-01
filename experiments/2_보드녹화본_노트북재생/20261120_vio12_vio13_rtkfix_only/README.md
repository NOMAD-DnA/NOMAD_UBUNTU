# 야지 vio12·vio13 녹화: RTK FIX만 쓰기 재생, vio12 OAK 끊김

| 항목 | 내용 |
|---|---|
| 분류 | `2_보드녹화본_노트북재생` (보드 녹화본 → 노트북 재생) |
| 날짜 | 2026-11-20 (KST) |
| 언급한 기록 | GPT/Codex · Claude · 컴퓨터 파일 |

## 목적
RTK FIX일 때만 GNSS를 쓰면 어떻게 되는지.

## 어디서 · 어떤 데이터
노트북(vio12는 Jetson에서 읽기 전용 요약 후 노트북 해석).

## 코드 판
run_fusion_replay_pi5.sh, `windowxy_require_rtk_fixed=true`, `gnss_gate=false`

## 방법
### 실제 실행 이력(기록 기준)
두 녹화를 RTK FIX만 조건으로 재생.

### 재현용 명령(이번에 실행하지 않음, 참고용)
```
bash tools/laptop_replay/vio_pi5/run_fusion_replay_pi5.sh <녹화> ... windowxy_require_rtk_fixed:=true
```

## 결과 수치
- vio12: OAK 영상·IMU가 0.2~41.7 s만 있음(Jetson OAK 로그 X_LINK_ERROR), RTK_FIXED 388 / FLOAT 105 / DGNSS 292, hAcc 중앙 0.25 m
- vio12: 42 s 안 FIX 12개뿐이라 정렬 못 함 → 융합 출력 0
- vio13(8분 12초): DGNSS 189 / FLOAT 303 / FIX 0 → 융합 출력 0
- vio13 VIO는 끊김·재시작 0

## 결론 · 한계
OAK 멈춘 원인(전원·케이블·발열) 미확인. 이후 평가 기준 녹화는 vio13.

## 원자료 위치(업로드 안 함)
공유 `NOMAD_센서녹화/20261120/124608_vio12`(9.7~9.9 G), `131757_vio13`(21 G)

## 이 폴더의 파일
작은 결과 파일만 복사했다(각 1 MB 미만). 원본은 그대로 두었다.

| 파일 | 원본 경로 | 비고 |
|---|---|---|
| `vio13_RTKFIX만_궤적.png` | `/home/user/samba/shared/NOMAD_센서녹화/20261120/131757_vio13/rosbag/20261120_131750_vio13/analysis_20261120/vio13_RTKFIX만_궤적.png` |  |

## 근거 기록
- log/NOMAD_모듈통합_리팩토링/로그기록.md 5085~5112행
- Claude 세션 d8470359(11-20)

경로는 작성자 노트북 기준이다(`log/…`, `관련자료/…`는 프로젝트 폴더 안). 이 저장소에는 없다.
