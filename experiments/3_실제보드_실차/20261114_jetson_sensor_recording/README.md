# Jetson 센서 원본 녹화 체계(VIO 없이) 구축·30초 시험·GUI 녹화 버튼 보드 시험

| 항목 | 내용 |
|---|---|
| 분류 | `3_실제보드_실차` (실제 보드·실차) |
| 날짜 | 2026-11-14~11-15 (KST) |
| 언급한 기록 | GPT/Codex · Claude · 컴퓨터 파일 |

## 목적
실차 데이터를 녹화해 VIO는 노트북에서 재현하기 위함(이후 2번 분류 실험들의 입력).

## 어디서 · 어떤 데이터
Jetson 실기(SSD `/mnt/ssd`).

## 코드 판
rosbag2 humble f4873d0c + qos 대기열 10→200 1줄 수정(diff는 Jetson SSD에만), 녹화 스크립트(이 저장소 `tools/jetson_recording/`)

## 방법
### 실제 실행 이력(기록 기준)
센서만 켜는 스크립트 + 녹화 스크립트로 30 s 시험, 11-15 GUI 녹화 버튼 시험.

### 재현용 명령(이번에 실행하지 않음, 참고용)
```
# Jetson (tools/jetson_recording/SSD_README.md 순서 따름)
findmnt /mnt/ssd
bash tools/jetson_recording/start_sensors.sh
bash tools/jetson_recording/record.sh <장면이름>
bash tools/jetson_recording/stop_record.sh; bash tools/jetson_recording/stop_sensors.sh
```

## 결과 수치
- 30 s 시험: OAK IMU 199.2 Hz, 흑백 10 Hz 손실 없음, 노트북 Jazzy에서 열림
- ZED IMU 시각 +0.33 s 차 발견(이후 녹화에선 0.005 s)
- 11-15 GUI 녹화 2차: 24토픽, 39.5 s, 13,861메시지, 0.75 GB. 1차는 C 로케일로 한글 장면 이름 정규식 실패 → 수정

## 결론 · 한계
record.sh의 /gps 토픽이 실제본과 다를 수 있음(로그 4841행). 녹화 중 Pi5·유선 연결 금지 등 주의는 SSD_README.

## 원자료 위치(업로드 안 함)
Jetson `/mnt/ssd/bags/`, 노트북 `관련자료/센서녹화_20261114/시험녹화`(670 MB, bag 포함)

## 이 폴더의 파일
작은 결과 파일만 복사했다(각 1 MB 미만). 원본은 그대로 두었다.

| 파일 | 원본 경로 | 비고 |
|---|---|---|
| `bag_info.txt` | `관련자료/센서녹화_20261114/시험녹화/20261114_165826_시험30초/bag_info.txt` |  |
| `topics.txt` | `관련자료/센서녹화_20261114/시험녹화/20261114_165826_시험30초/topics.txt` |  |
| `info.txt` | `관련자료/센서녹화_20261114/시험녹화/20261114_165826_시험30초/info.txt` |  |

## 근거 기록
- log/NOMAD_모듈통합_리팩토링/로그기록.md 3700~3726, 3954~3969행
- Claude 세션 19170f82(11-14)

경로는 작성자 노트북 기준이다(`log/…`, `관련자료/…`는 프로젝트 폴더 안). 이 저장소에는 없다.
