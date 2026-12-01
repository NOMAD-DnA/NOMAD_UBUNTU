# vio10(단독)·vio11(RTK 시도, 실제 DGNSS) 녹화 재생과 window_xy 조정

| 항목 | 내용 |
|---|---|
| 분류 | `2_보드녹화본_노트북재생` (보드 녹화본 → 노트북 재생) |
| 날짜 | 2026-11-19 (KST) |
| 언급한 기록 | GPT/Codex · Claude · 컴퓨터 파일 |
| 표시 | 기록 불일치(지표 다름) → 둘 다 기록 |

## 목적
정렬 불확실도·가중치 상한·램프·yaw 묶기·늦은 VIO 유지 등 옵션 효과 확인.

## 어디서 · 어떤 데이터
노트북. 건물 밖↔실내 왕복 녹화 2개(Jetson에서 복사, md5 일치).

## 코드 판
`forks/gnss_windowxy_ws` build16~30(.windowxy_v10~v24 백업), `make_replay_html.py`, `run_fusion_only_replay.sh`

## 방법
### 실제 실행 이력(기록 기준)
fusion_only 재생 약 30회(VIO 원본 재사용).

### 재현용 명령(이번에 실행하지 않음, 참고용)
```
bash tools/laptop_replay/vio_pi5/run_fusion_only_replay.sh <녹화> <VIO 결과 폴더> <인자...>
```

## 결과 수치
- vio10: 전부 SINGLE(hAcc 6.5~9 m), 정렬 실패
- vio11: RTK FIXED·FLOAT 0(DGNSS 391, NO_FIX 232), 잔차 기반 yaw로 105 s 정렬(30쌍, σ 3.0°)
- vio11 최종3: 끝(600 s~) 융합−GNSS 0.3 m, 같은 문 출입 차 2.9 m(GPT 기록)
- 같은 판의 융합 끝↔VIO 시작 최선 3.0~3.1 m, 건물 진입 끌림 약 6~7 m 미해결(Claude 기록)
- 회전 손실(재기준 4회로 약 18°) 원인 확정·해결
- 재생 /basalt/odom 10.00 Hz

## 결론 · 한계
vio11 하나에 맞춘 값이라 과적합 가능. 11-20 사용자 결정으로 vio11은 기준 녹화에서 제외(자료 보존).

## 원자료 위치(업로드 안 함)
공유 `NOMAD_센서녹화/20261119/152511_vio10`(11~12 G), `154003_vio11`(13~25 G, 분석 폴더 mp4·html 포함)

## 이 폴더의 파일
작은 결과 파일만 복사했다(각 1 MB 미만). 원본은 그대로 두었다.

| 파일 | 원본 경로 | 비고 |
|---|---|---|
| `vio11_최종3_궤적.png` | `/home/user/samba/shared/NOMAD_센서녹화/20261119/154003_vio11/rosbag/20261119_153956_vio11/analysis_20261119/vio11_최종3_궤적.png` |  |
| `vio11_RTK_궤적.png` | `/home/user/samba/shared/NOMAD_센서녹화/20261119/154003_vio11/rosbag/20261119_153956_vio11/analysis_20261119/vio11_RTK_궤적.png` |  |
| `vio11_잔차정렬_15m_궤적.png` | `/home/user/samba/shared/NOMAD_센서녹화/20261119/154003_vio11/rosbag/20261119_153956_vio11/analysis_20261119/vio11_잔차정렬_15m_궤적.png` |  |
| `vio11_회전손실수정_D3_궤적.png` | `/home/user/samba/shared/NOMAD_센서녹화/20261119/154003_vio11/rosbag/20261119_153956_vio11/analysis_20261119/vio11_회전손실수정_D3_궤적.png` |  |
| `vio10_속도기준만_궤적.png` | `/home/user/samba/shared/NOMAD_센서녹화/20261119/152511_vio10/rosbag/20261119_152504_vio10/analysis_20261119/vio10_속도기준만_궤적.png` |  |

## 근거 기록
- log/NOMAD_모듈통합_리팩토링/로그기록.md 4942~5038행
- Claude 세션 d8470359 요약(11-19~20)

경로는 작성자 노트북 기준이다(`log/…`, `관련자료/…`는 프로젝트 폴더 안). 이 저장소에는 없다.
