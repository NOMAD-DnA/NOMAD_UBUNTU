# nomad_localization — Pi5 운영판 (drift_correction)

같은 폴더의 `README.md`는 원본 그대로 둔 옛 실행 안내다. 이 파일이 업로드 설명이다.

- 무엇: VIO(`/basalt/odom`) + GNSS 융합기 `fusion_node`(C++, Ceres 슬라이딩 윈도우). 문서 표기: Basalt VIO 10 Hz · 최적화 10 Hz · 위치 출력 10 Hz · GNSS 1 Hz. 슬라이딩 윈도우 포즈는 Basalt 자세의 절반(5 Hz, 0.2 s 간격)으로 줄여 사용. 코드 설정값은 바꾸지 않았다.
- 판 구분(융합기는 세 판이 있다):
  | 판 | 위치 | fusion_node.cpp sha256 | 쓰인 곳 |
  |---|---|---|---|
  | **운영판(이 폴더)** | `src/nomad_localization` | `5dcc1791…` | Pi5 `~/nomad_ws` 운영, `gnss_fusion_mode: drift_correction` |
  | 시험판 window_xy v3 | `src/pi5_fusion_test_kit` | `844ef2c5…` | Pi5 시험 작업공간, VIO 시험기 버튼으로 전환 |
  | 노트북 개발본 v34 | `dev/fusion_windowxy_laptop` | `e19a1ad3…` | 노트북 녹화본 재현만, 보드 미반영 |
- 실행 위치: **Pi5 실기**. 실행 `scripts/pi5/run_fusion.sh`, 설정 `config/pi5/fusion_independent.yaml`(추정 재구성본, 그 폴더 README 참고).
- 배포 근거(로컬 사본 기준, 보드 대조 전): 11-13 00:3x Pi5 반영. 11-16 23:50 시험판 설치 때 보드 `fusion_node.cpp`가 `5dcc…`와 같음을 확인.
- 출처: `관련자료/보드코드_읽기_20261111/수정본_GNSS_20261112/nomad_localization` (build/install/log 제외).
- 빌드: `colcon build --packages-select nomad_localization --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON` (의존: Ceres, Eigen, `nomad_interfaces`(GnssQuality), `nomad_gnss_msgs`).
- 참고: `scripts/vio_supervisor.py`, `launch/basalt.launch.py`, `config/fusion_independent.yaml`은 원본 패키지에 들어 있던 옛 파일이다. 현재 VIO 감시는 C++ `nomad_vio_supervisor`가 맡는다. 패키지 안 `config/fusion_independent.yaml`(sha `117b4ff6…`)은 보드 실행 설정과 다르다.

## 빌드 주의 (2026-12-01 노트북 확인)
이 브랜치(`feat/local`)에 이미 있는 `src/nomad_interfaces`(10월 판)에는 `GnssQuality.msg`가 없어 이대로는 빌드가 실패한다(`nomad_interfaces/msg/gnss_quality.hpp` 없음). Pi5 11-11 사본의 `nomad_interfaces`(GnssQuality·PlanningCostLayers 포함)로 바꾸면 노트북 Jazzy에서 빌드·테스트가 통과했다. `nomad_interfaces`는 팀 공용이라 이번에 바꾸지 않았다 — 정리 방법은 결정 필요.
