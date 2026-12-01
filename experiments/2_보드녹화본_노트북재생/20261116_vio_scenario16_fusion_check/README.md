# 'vio시나리오16일_1' 보정 VIO + 융합 재생, GNSS 제외 대조, window 비교

| 항목 | 내용 |
|---|---|
| 분류 | `2_보드녹화본_노트북재생` (보드 녹화본 → 노트북 재생) |
| 날짜 | 2026-11-16 (KST) |
| 언급한 기록 | GPT/Codex · Claude · 컴퓨터 파일 |
| 표시 | 정정된 결론 포함 |

## 목적
drift_correction이 실제로 위치를 좋게 하는지 대조군으로 확인.

## 어디서 · 어떤 데이터
노트북. 11-16 20:56 녹화(251 s).

## 코드 판
`forks/gnss_drift_ws`, `run_fusion_replay_cal.sh`(GPS_TOPICS·OUT_TAG·FUSION_ARGS 추가), compare_fusion.py

## 방법
### 실제 실행 이력(기록 기준)
+2.49° VIO + drift_correction / window / GNSS 없음(대조) 재생 비교.

### 재현용 명령(이번에 실행하지 않음, 참고용)
```
GPS_TOPICS=... OUT_TAG=... bash tools/laptop_replay/gnss_windowxy/run_fusion_replay_cal.sh <녹화> <calib> 1.0
```

## 결과 수치
- VIO 경로 67.3 m, 끝↔출발 4.15 m, z +0.11 cm/m
- 융합−VIO 최대 2.93 m(GNSS 있음) vs 0.37 m(GNSS 없음)
- drift 끝 1.34 m는 약 29° 방향 미정렬 상태의 평행이동 부산물 → 무효
- window: 튀는 실내 GPS를 따라가 끝 3.47 m, 최대 21.5 m 벗어남

## 결론 · 한계
NOMAD IO에 올렸던 '4.15→1.34 m 개선' 문구는 정정 후 삭제. 이 결과로 window_xy 재설계. 실외 RTK 녹화 필요로 결론.

## 원자료 위치(업로드 안 함)
공유 `NOMAD_센서녹화/20261116/205641_vio시나리오16일_1`(6.4 GB)

## 이 폴더의 파일
작은 결과 파일만 복사했다(각 1 MB 미만). 원본은 그대로 두었다.

| 파일 | 원본 경로 | 비고 |
|---|---|---|
| `compare_out.txt` | `/home/user/samba/shared/NOMAD_센서녹화/20261116/205641_vio시나리오16일_1/rosbag/20261116_205634_vio시나리오16일_1/fusion_compare_20261116/compare_out.txt` |  |
| `compare_traj.png` | `/home/user/samba/shared/NOMAD_센서녹화/20261116/205641_vio시나리오16일_1/rosbag/20261116_205634_vio시나리오16일_1/fusion_compare_20261116/compare_traj.png` |  |
| `windowxy_enu.png` | `/home/user/samba/shared/NOMAD_센서녹화/20261116/205641_vio시나리오16일_1/rosbag/20261116_205634_vio시나리오16일_1/fusion_compare_20261116/windowxy_enu.png` |  |

## 근거 기록
- log/NOMAD_모듈통합_리팩토링/로그기록.md 4414~4441행
- Claude 세션 d8470359 요약(11-16)

경로는 작성자 노트북 기준이다(`log/…`, `관련자료/…`는 프로젝트 폴더 안). 이 저장소에는 없다.
