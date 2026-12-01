# vio11 z 고정 / z=VIO 높이, 거르기 1·2·4 m 비교

| 항목 | 내용 |
|---|---|
| 분류 | `2_보드녹화본_노트북재생` (보드 녹화본 → 노트북 재생) |
| 날짜 | 2026-11-20 (KST) |
| 언급한 기록 | GPT/Codex · 컴퓨터 파일 |

## 목적
높이 처리와 거르기 기준이 수평 오차에 주는 영향.

## 어디서 · 어떤 데이터
노트북. FINAL3 VIO 결과를 재사용해 융합만 재생.

## 코드 판
`forks/gnss_windowxy_ws` build26~27(.windowxy_v21_zfix)

## 방법
### 실제 실행 이력(기록 기준)
z 고정 / VIO 높이, 거르기 1/2/4 m, 정지 구간 중력 방향 비교.

### 재현용 명령(이번에 실행하지 않음, 참고용)
```
bash tools/laptop_replay/vio_pi5/run_fusion_only_replay.sh <vio11> <FINAL3 VIO> windowxy_z_follow_vio:=true ...
```

## 결과 수치
- z 고정해도 실내 수평 어긋남이 0.7 m 더 커짐(z가 주원인 아님)
- 거르기 4/2 m: 문 3.1/2.9 m, 1 m는 GNSS 63개만 사용·끝 7.5 m
- 'VIO 세계 0.7° 기울어짐' 가설은 지지 안 됨

## 결론 · 한계
최종적으로 z는 VIO 높이 그대로(windowxy_z_follow_vio) 사용.

## 원자료 위치(업로드 안 함)
공유 `NOMAD_센서녹화/20261119/154003_vio11`

## 이 폴더의 파일
작은 결과 파일만 복사했다(각 1 MB 미만). 원본은 그대로 두었다.

| 파일 | 원본 경로 | 비고 |
|---|---|---|
| `vio11_z고정_yaw고정끔_궤적.png` | `/home/user/samba/shared/NOMAD_센서녹화/20261119/154003_vio11/rosbag/20261119_153956_vio11/analysis_20261119/vio11_z고정_yaw고정끔_궤적.png` |  |
| `vio11_z고정_yaw고정_거르기2m_궤적.png` | `/home/user/samba/shared/NOMAD_센서녹화/20261119/154003_vio11/rosbag/20261119_153956_vio11/analysis_20261119/vio11_z고정_yaw고정_거르기2m_궤적.png` |  |

## 근거 기록
- log/NOMAD_모듈통합_리팩토링/로그기록.md 5039~5071행

경로는 작성자 노트북 기준이다(`log/…`, `관련자료/…`는 프로젝트 폴더 안). 이 저장소에는 없다.
