# Pi5 + OAK 단독 VIO(Basalt / OpenVINS) 실행·손 이동 시험

| 항목 | 내용 |
|---|---|
| 분류 | `3_실제보드_실차` (실제 보드·실차) |
| 날짜 | 2026-10-21 (KST) |
| 언급한 기록 | GPT/Codex · 컴퓨터 파일 |

## 목적
Pi5에서 VIO가 실시간으로 도는지.

## 어디서 · 어떤 데이터
Pi5(Humble 컨테이너)에 OAK 직결, 손에 들고 이동. 차량 미장착.

## 코드 판
Pi `~/ws/vio_humble_ws`(Python 브리지 경로). 이후 OAK→Jetson→Pi5 C++ 구조와 다름.

## 방법
### 실제 실행 이력(기록 기준)
Basalt 15초, OpenVINS 15초, 사용자 직접 이동(manual_walk, OpenVINS --fps 5).

### 재현용 명령(이번에 실행하지 않음, 참고용)
```
# 당시 Pi5에서 실제 실행한 형식 (원본 기록)
./run.sh basalt setup_basalt --seconds 15 --record-bag
./run.sh openvins reconnect_openvins --fps 5 --seconds 15
./run.sh openvins manual_walk --fps 5
```

## 결과 수치
- Basalt: 38포즈 / 5.227 Hz, 출력 지연(mapped age) 7.459 s → 실시간 통과 아님
- OpenVINS(재연결 후): 1302포즈 / 14.974 s / 86.884 Hz(IMU 전파 출력)
- 손 이동 65 s: 추정 경로 55.5 m, 시작–끝 42.5 m(실제 복귀 여부 미확인, ATE 아님)
- USB2(HIGH) 연결, 재오픈 X_LINK_ERROR 반복

## 결론 · 한계
Pi5 단독 OAK 직결 경로는 부적합 판단의 근거. 원인(전원·케이블·SDK)은 미확정.

## 원자료 위치(업로드 안 함)
Pi `~/ws/vio_humble_ws/results/20261021_*`, 노트북 사본 `rpi_vio_setup/verification/results`(6.8 MB)

## 이 폴더의 파일
작은 결과 파일만 복사했다(각 1 MB 미만). 원본은 그대로 두었다.

| 파일 | 원본 경로 | 비고 |
|---|---|---|
| `basalt_165938_summary.json` | `rpi_vio_setup/verification/results/20261021_165938_setup_basalt_basalt/summary.json` |  |
| `openvins_171138_summary.json` | `rpi_vio_setup/verification/results/20261021_171138_reconnect_openvins_openvins/summary.json` |  |
| `manual_walk_172030_summary.json` | `rpi_vio_setup/verification/results/20261021_172030_manual_walk_openvins/summary.json` |  |
| `manual_walk_172030_trajectory.png` | `rpi_vio_setup/verification/results/20261021_172030_manual_walk_openvins/trajectory.png` |  |

## 근거 기록
- log/RaspberryPi_VIO/로그기록.md 3~28행

경로는 작성자 노트북 기준이다(`log/…`, `관련자료/…`는 프로젝트 폴더 안). 이 저장소에는 없다.
