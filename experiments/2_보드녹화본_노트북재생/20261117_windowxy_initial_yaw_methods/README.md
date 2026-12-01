# window_xy 융합 + 초기 yaw 정렬 방법 비교(GNSS 쌍 / 지자계 / 지자계+직진 GNSS)

| 항목 | 내용 |
|---|---|
| 분류 | `2_보드녹화본_노트북재생` (보드 녹화본 → 노트북 재생) |
| 날짜 | 2026-11-16~17 (KST) |
| 언급한 기록 | GPT/Codex · Claude · 컴퓨터 파일 |

## 목적
VIO 좌표에 GNSS xy만 넣는 새 모드(window_xy)의 초기 방향 정렬 방법 고르기.

## 어디서 · 어떤 데이터
노트북. 팀원 실차 야지 녹화 4개(양갈래·오르막·직진·경사2)와 테라스 vio6.

## 코드 판
`forks/gnss_windowxy_ws` fusion_node windowxy_v3 → v4_mag → mag_gnss(백업 파일 이름 기준), `forks/vio_pi5_ws`

## 방법
### 실제 실행 이력(기록 기준)
initial_yaw = gnss / mag / mag_gnss로 재생, 정렬 시점·잔차 비교.

### 재현용 명령(이번에 실행하지 않음, 참고용)
```
bash tools/laptop_replay/vio_pi5/run_fusion_replay_pi5.sh <녹화 폴더> ...   # 태그 _pi5, _pi5_mag, _pi5_maggnss, _d1
```

## 결과 수치
- 방법1(mag): 경사2 2.3 s 정렬(−159.7°), 이동만 맞춘 융합−GNSS 0.31 m / 직진 3.5 s·0.39 m / 오르막 실패 / 테라스 1.7 s·1.01 m
- 방법2(mag_gnss d1): 경사2 95 s·19.7 m에서 정렬(−165.8°, σ 4.9°)·0.26 m, 나머지는 정렬 대기로 끝남
- GNSS 쌍 정렬(초기판): 경사2 37쌍·19 m·σ_yaw 12.4° → 미정렬
- 야지 GNSS 위성 31, 정지 흔들림 3~5 cm

## 결론 · 한계
녹화 몇 개 기준. 이후 vio11·vio13 단계에서 정렬 방식이 계속 바뀜.

## 원자료 위치(업로드 안 함)
공유 `NOMAD_센서녹화/20261116/`(양갈래 2.7 G, 오르막 2.3 G, 직진 1.4 G, 경사2 3.1 G), `20261117/013725_vio6`(4.2 G), `initial_yaw_compare_20261117`(448 M, mp4 포함)

## 이 폴더의 파일
작은 결과 파일만 복사했다(각 1 MB 미만). 원본은 그대로 두었다.

| 파일 | 원본 경로 | 비고 |
|---|---|---|
| `compare.md` | `/home/user/samba/shared/NOMAD_센서녹화/initial_yaw_compare_20261117/compare.md` |  |
| `compare.png` | `/home/user/samba/shared/NOMAD_센서녹화/initial_yaw_compare_20261117/compare.png` |  |
| `gnss_align_long3.md` | `/home/user/samba/shared/NOMAD_센서녹화/initial_yaw_compare_20261117/gnss_align_long3.md` |  |
| `gnss_align_long3.png` | `/home/user/samba/shared/NOMAD_센서녹화/initial_yaw_compare_20261117/gnss_align_long3.png` |  |
| `io_results.json` | `/home/user/samba/shared/NOMAD_센서녹화/initial_yaw_compare_20261117/io/results.json` |  |
| `io_gnss_status.json` | `/home/user/samba/shared/NOMAD_센서녹화/initial_yaw_compare_20261117/io/gnss_status.json` |  |
| `io_compare3.md` | `/home/user/samba/shared/NOMAD_센서녹화/initial_yaw_compare_20261117/io/compare3.md` |  |

## 근거 기록
- log/NOMAD_모듈통합_리팩토링/로그기록.md 4442~4463, 4490~4562행
- Claude 세션 d8470359 요약(11-16~17)

경로는 작성자 노트북 기준이다(`log/…`, `관련자료/…`는 프로젝트 폴더 안). 이 저장소에는 없다.
