# Jetson OAK 영상·IMU → Pi5 Basalt(Python 발행, Wi-Fi → 직결 LAN)

| 항목 | 내용 |
|---|---|
| 분류 | `3_실제보드_실차` (실제 보드·실차) |
| 날짜 | 2026-11-05 (KST) |
| 언급한 기록 | GPT/Codex · 컴퓨터 파일 |

## 목적
카메라를 Jetson에 두고 VIO만 Pi5에서 도는 구조 확인.

## 어디서 · 어떤 데이터
OAK를 Jetson으로 옮기고 Pi5 Basalt로 전달. Wi-Fi 후 직결 LAN.

## 코드 판
`관련자료/Jetson_OAK_to_Pi5_20261105/oak_v2_ros.py`(Python, 업로드 대상 아님)

## 방법
### 실제 실행 이력(기록 기준)
좌우 영상 + IMU만 DDS로 전달.

### 재현용 명령(이번에 실행하지 않음, 참고용)
(Python 경로라 재현 안 함)

## 결과 수치
- Wi-Fi: 영상 4.4 Hz, IMU 152 Hz, 최대 간격 1.1 s, 궤적 발산
- LAN 후에도 Jetson Python 발행 약 5.1 Hz 병목(Image.data bytes 대입 평균 94.7 ms)
- Basalt IMU overflow 경고 111회

## 결론 · 한계
C/C++ 전환의 직접 계기.

## 원자료 위치(업로드 안 함)
Pi5 `~/nomad_ws/log/jetson_oak_vio_20261105_182500`, Jetson `oak_to_pi5_wired_20261105_093805`, 노트북 사본 500 KB

## 이 폴더의 파일
작은 결과 파일만 복사했다(각 1 MB 미만). 원본은 그대로 두었다.

| 파일 | 원본 경로 | 비고 |
|---|---|---|
| `live_ready_20261105_182722.json` | `관련자료/Jetson_OAK_to_Pi5_20261105/확인결과/jetson_oak_vio_20261105_182500/live_ready_20261105_182722.json` |  |
| `live_ready_20261105_182722.png` | `관련자료/Jetson_OAK_to_Pi5_20261105/확인결과/jetson_oak_vio_20261105_182500/live_ready_20261105_182722.png` |  |
| `stop_summary.json` | `관련자료/Jetson_OAK_to_Pi5_20261105/확인결과/jetson_oak_vio_20261105_182500/pi5/stop_summary.json` |  |

## 근거 기록
- log/NOMAD_모듈통합_리팩토링/로그기록.md 744~768행

경로는 작성자 노트북 기준이다(`log/…`, `관련자료/…`는 프로젝트 폴더 안). 이 저장소에는 없다.
