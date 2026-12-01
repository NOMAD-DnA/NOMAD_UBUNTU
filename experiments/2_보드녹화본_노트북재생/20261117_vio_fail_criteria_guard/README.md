# VIO 실패 판정 기준 정량화 + guard(IMU 비교) + IMU/GNSS 잇기 재생

| 항목 | 내용 |
|---|---|
| 분류 | `2_보드녹화본_노트북재생` (보드 녹화본 → 노트북 재생) |
| 날짜 | 2026-11-17 (KST) |
| 언급한 기록 | GPT/Codex · Claude · 컴퓨터 파일 |

## 목적
특징점·속도·IMU로 VIO 실패를 판정하는 기준 찾기, 잇기 효과 확인.

## 어디서 · 어떤 데이터
노트북. 정상 녹화 9개 + camcut 사본 + 야간·test3.

## 코드 판
`forks/gnss_windowxy_ws` fusion_node(.windowxy_v6_guard_bridge, _guard2), feat_stats.py, imu_rule_sweep.py

## 방법
### 실제 실행 이력(기록 기준)
규칙 24변형 스윕 → vio_guard 구현 → _pi5_mag_guard/_guard2 재생.

### 재현용 명령(이번에 실행하지 않음, 참고용)
```
bash tools/laptop_replay/vio_pi5/run_fusion_replay_pi5.sh <녹화> ...   # 태그 _pi5_mag_guard2
```

## 결과 수치
- 특징점 개수로는 판정 불가(낮 257~274, 밤 186~202, 발산 전후 191 고정)
- IMU 규칙(창 2 s, 3배 + 0.5 m/s, 0.5 s): 정상 9개 오탐 0
- camcut 40~60: 실패 38.2~55.9 s 감지, 오차 8.92 m → 최대 0.77 m·끝 0.66 m
- camcut 98~106: 최대 1.27 m·끝 0.58 m
- 야간 22:11: 정렬 전이라 잇기 없음, 최대 102→42 m; test3 26→4.3 m
- 재생 지연(최대 0.61 s) 때문에 끊김 기준 1.5 s로 수정

## 결론 · 한계
guard는 노트북 포크에만 있고 보드 미반영. 1.5 s 기준은 Pi5 지연에서 확인 필요.

## 원자료 위치(업로드 안 함)
각 녹화 폴더 `fusion_replay_20261117_*_guard*`(result_bag 제외)

## 이 폴더의 파일
작은 결과 파일만 복사했다(각 1 MB 미만). 원본은 그대로 두었다.

| 파일 | 원본 경로 | 비고 |
|---|---|---|
| `VIO_실패판정_조건안.md` | `/home/user/samba/shared/NOMAD_센서녹화/initial_yaw_compare_20261117/vio_health_stats/VIO_실패판정_조건안.md` |  |

## 근거 기록
- log/NOMAD_모듈통합_리팩토링/로그기록.md 4573~4633행
- Claude 세션 d8470359 요약(11-17)

경로는 작성자 노트북 기준이다(`log/…`, `관련자료/…`는 프로젝트 폴더 안). 이 저장소에는 없다.
