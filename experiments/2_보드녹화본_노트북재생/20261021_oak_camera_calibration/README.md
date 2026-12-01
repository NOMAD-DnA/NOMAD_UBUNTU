# OAK-D Lite 내부·좌우 외부 보정(Pi5에서 체커보드 촬영 → 노트북 계산)

| 항목 | 내용 |
|---|---|
| 분류 | `2_보드녹화본_노트북재생` (보드 녹화본 → 노트북 재생) |
| 날짜 | 2026-10-21 (KST) |
| 언급한 기록 | GPT/Codex · 컴퓨터 파일 |

## 목적
공칭 보정 대신 측정 보정을 쓸 수 있는지 확인.

## 어디서 · 어떤 데이터
촬영은 Pi5+OAK(실물), 계산은 노트북 OpenCV.

## 코드 판
`rpi_vio_setup/tools/calibrate_intrinsics.py` 등(업로드 대상 아님), 버전은 이 폴더 `source_versions.json`.

## 방법
### 실제 실행 이력(기록 기준)
체커보드(24 mm, 9×6) 촬영 2회 + 연속 1회(3구간) → 5세트 교차 재투영 검증, IMU 회전 진단.

### 재현용 명령(이번에 실행하지 않음, 참고용)
(rpi_vio_setup/README.md 참고)

## 결과 수치
- 검증 RMS 약 0.10~0.18 px
- 기선 74.1~75.3 mm
- 카메라–IMU 외부 보정은 Kalibr 전체 보정이 아니어서 미채택

## 결론 · 한계
VIO 설정·EEPROM은 바꾸지 않았다. 개인 확인용 `private_continuous_all`은 공유 금지로 기록돼 있어 제외.

## 원자료 위치(업로드 안 함)
Pi `calibration_data/20261021_180622`, `_213709`, `_221326`(각 수백 MiB), 노트북 `rpi_vio_setup/calibration`(15 MB)

## 이 폴더의 파일
작은 결과 파일만 복사했다(각 1 MB 미만). 원본은 그대로 두었다.

| 파일 | 원본 경로 | 비고 |
|---|---|---|
| `five_camera_comparison_README.md` | `rpi_vio_setup/calibration/five_camera_comparison/README.md` |  |
| `180622_README.md` | `rpi_vio_setup/calibration/20261021_180622/README.md` |  |
| `quality_audit.json` | `rpi_vio_setup/calibration/20261021_180622/quality_audit.json` |  |
| `intrinsics.json` | `rpi_vio_setup/calibration/20261021_180622/intrinsics.json` |  |
| `source_versions.json` | `rpi_vio_setup/source_versions.json` |  |

## 근거 기록
- log/RaspberryPi_VIO/로그기록.md 29~99행
- rpi_vio_setup/README.md

경로는 작성자 노트북 기준이다(`log/…`, `관련자료/…`는 프로젝트 폴더 안). 이 저장소에는 없다.
