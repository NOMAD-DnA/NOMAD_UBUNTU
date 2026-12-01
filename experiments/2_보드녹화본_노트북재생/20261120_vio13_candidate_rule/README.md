# vio13 기준 융합 후보 규칙 결정(거르기·정렬·yaw 고정·높이 VIO) + simple 모드

| 항목 | 내용 |
|---|---|
| 분류 | `2_보드녹화본_노트북재생` (보드 녹화본 → 노트북 재생) |
| 날짜 | 2026-11-20 (KST) |
| 언급한 기록 | GPT/Codex · Claude · 컴퓨터 파일 |

## 목적
실차 녹화 1개로 쓸 수 있는 융합 규칙 정하기.

## 어디서 · 어떤 데이터
노트북. vio13(야지 왕복, RTK FIX 0).

## 코드 판
`forks/gnss_windowxy_ws` build28~32(.windowxy_v24_simple, v25_rollback), 인자 파일 `fusion_candidate_20261120_args.txt`(이 폴더 사본, 저장소 `dev/fusion_windowxy_laptop/`에도 있음)

## 방법
### 실제 실행 이력(기록 기준)
쌍 유지, 60초 비교 끔, 10초 2 m 거르기, yaw 고정 1°/120 s, z=VIO 높이, simple 모드, 루프 조정 스윕(A~L).

### 재현용 명령(이번에 실행하지 않음, 참고용)
```
bash tools/laptop_replay/vio_pi5/run_fusion_only_replay.sh <vio13> <VIO 결과> $(cat fusion_candidate_20261120_args.txt)
```

## 결과 수치
- 쌍 유지로 정렬 실패(해 종류 전환 54회) 해결
- 후보 규칙: 정렬 44 s, 끝 융합−GNSS 0.1 m, 전체 중앙 1.0~1.7 m(판에 따라)
- simple 모드: yaw 고정 없으면 map yaw 최대 58.8° 흔들림·끝 10.5 m, 켜면 끝 0.1 m·중앙 0.6 m
- 창 20초 판(SW_G_win20): 끝↔VIO 시작 0.50 m(VIO 단독 9.9 m)
- J판: 두 번 지난 길 중앙 0.79 m

## 결론 · 한계
GNSS가 RTK가 아니어서 'GNSS 대비'는 참값 대비가 아니다. 녹화 1개 기준. 보드 미반영(노트북 포크만).

## 원자료 위치(업로드 안 함)
공유 `NOMAD_센서녹화/20261120/131757_vio13`(휴대폰 영상 phone/ 포함, 업로드 안 함)

## 이 폴더의 파일
작은 결과 파일만 복사했다(각 1 MB 미만). 원본은 그대로 두었다.

| 파일 | 원본 경로 | 비고 |
|---|---|---|
| `vio13_VIO_융합_시작끝_창20초.png` | `/home/user/samba/shared/NOMAD_센서녹화/20261120/131757_vio13/rosbag/20261120_131750_vio13/analysis_20261120/vio13_VIO_융합_시작끝_창20초.png` |  |
| `vio13_VIO_융합_시작끝.png` | `/home/user/samba/shared/NOMAD_센서녹화/20261120/131757_vio13/rosbag/20261120_131750_vio13/analysis_20261120/vio13_VIO_융합_시작끝.png` |  |
| `vio13_새방식_yaw고정_1m_궤적.png` | `/home/user/samba/shared/NOMAD_센서녹화/20261120/131757_vio13/rosbag/20261120_131750_vio13/analysis_20261120/vio13_새방식_yaw고정_1m_궤적.png` |  |
| `vio13_조절값_궤적.png` | `/home/user/samba/shared/NOMAD_센서녹화/20261120/131757_vio13/rosbag/20261120_131750_vio13/analysis_20261120/vio13_조절값_궤적.png` |  |
| `fusion_candidate_20261120_args.txt` | `/home/user/nomad_laptop_test_ws/forks/gnss_windowxy_ws/fusion_candidate_20261120_args.txt` |  |
| `SW_G_win20_info.txt` | `/home/user/samba/shared/NOMAD_센서녹화/20261120/131757_vio13/rosbag/20261120_131750_vio13/fusion_only_20261120_175248_SW_G_win20/info.txt` |  |

## 근거 기록
- log/NOMAD_모듈통합_리팩토링/로그기록.md 5100~5145행
- Claude 메모리 fusion-candidate-rule-20261120.md

경로는 작성자 노트북 기준이다(`log/…`, `관련자료/…`는 프로젝트 폴더 안). 이 저장소에는 없다.
