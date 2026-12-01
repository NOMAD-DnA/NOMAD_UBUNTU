# 'vio실험18일'(테라스↔실내 690 s) GNSS 거르기·정렬 고정·복귀 오차

| 항목 | 내용 |
|---|---|
| 분류 | `2_보드녹화본_노트북재생` (보드 녹화본 → 노트북 재생) |
| 날짜 | 2026-11-18 (KST) |
| 언급한 기록 | GPT/Codex · Claude · 컴퓨터 파일 |

## 목적
건물 옆·실내 출입 때 GNSS 끌림을 거르기로 막을 수 있는지.

## 어디서 · 어떤 데이터
노트북. 단독 측위(SINGLE)만 있는 녹화.

## 코드 판
`forks/gnss_windowxy_ws`(.windowxy_v7_gate ~ v10_still), run_fusion_replay_pi5.sh START_OFFSET

## 방법
### 실제 실행 이력(기록 기준)
거르기 1/1.5/2 m, 10 s/3 s, 점진 복귀, 정렬 전 출력 보류, 정지 중 GNSS 이동 거르기 등 약 15회 재생.

### 재현용 명령(이번에 실행하지 않음, 참고용)
```
START_OFFSET=<초> bash tools/laptop_replay/vio_pi5/run_fusion_replay_pi5.sh <녹화> ...
```

## 결과 수치
- GNSS SINGLE 539 / NO_FIX 151, RTK 0, 실외 hAcc 중앙 2.1~3.1 m
- 같은 정지점 두 번: GNSS 자체가 4.8~5.3 m 다름 → 정답 역할 불가
- VIO만 5.9~6.6 m(경로 96 m의 6~7%)
- 거르기로 '끌림 >2 m' 초: M1 137→26, M2 147→35, test4 13→0
- 정렬 순간 1 s 최대 당김 1.01→0.48 m, 끝 오차는 개선 안 됨

## 결론 · 한계
기준 진실이 없어 건물 근처 정확도 개선 여부는 판단 불가. RTK·루프 클로저 등은 제안(미검증). 1개 재생은 파라미터 형식 오류로 실패(FAILED_param_int, 결과로 안 씀).

## 원자료 위치(업로드 안 함)
공유 `NOMAD_센서녹화/20261118/094919_vio실험18일`(12.9 GiB~15 G)

## 이 폴더의 파일
작은 결과 파일만 복사했다(각 1 MB 미만). 원본은 그대로 두었다.

| 파일 | 원본 경로 | 비고 |
|---|---|---|
| `GNSS_거르기_조건안.md` | `/home/user/samba/shared/NOMAD_센서녹화/20261118/094919_vio실험18일/rosbag/20261118_094912_vio실험18일/sensor_check_20261118/GNSS_거르기_조건안.md` |  |
| `VIO_GNSS_해결방법_조사.md` | `/home/user/samba/shared/NOMAD_센서녹화/20261118/094919_vio실험18일/rosbag/20261118_094912_vio실험18일/sensor_check_20261118/VIO_GNSS_해결방법_조사.md` |  |
| `vio_vs_gnss.png` | `/home/user/samba/shared/NOMAD_센서녹화/20261118/094919_vio실험18일/rosbag/20261118_094912_vio실험18일/sensor_check_20261118/vio_vs_gnss.png` |  |
| `loop_from300_gate10_anchor.png` | `/home/user/samba/shared/NOMAD_센서녹화/20261118/094919_vio실험18일/rosbag/20261118_094912_vio실험18일/sensor_check_20261118/loop_from300_gate10_anchor.png` |  |
| `loop_from300_still1m.png` | `/home/user/samba/shared/NOMAD_센서녹화/20261118/094919_vio실험18일/rosbag/20261118_094912_vio실험18일/sensor_check_20261118/loop_from300_still1m.png` |  |
| `last30_gnss_vio.png` | `/home/user/samba/shared/NOMAD_센서녹화/20261118/094919_vio실험18일/rosbag/20261118_094912_vio실험18일/sensor_check_20261118/last30_gnss_vio.png` |  |

## 근거 기록
- log/NOMAD_모듈통합_리팩토링/로그기록.md 4634~4887행
- Claude 세션 d8470359 요약(11-18)

경로는 작성자 노트북 기준이다(`log/…`, `관련자료/…`는 프로젝트 폴더 안). 이 저장소에는 없다.
