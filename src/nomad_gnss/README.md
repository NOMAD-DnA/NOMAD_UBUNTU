# nomad_gnss — GNSS 수신기 + RTK 중계 (C++)

- 무엇: u-blox ZED-F9P를 직렬로 읽어 `/gps/fix`, `/gps/quality`, `/gps/signal_quality`를 낸다(NAV-PVT/DOP/SAT, GNSS 1 Hz). NTRIP RTK 보정은 선택 기능이며 GUI가 UNIX 소켓으로 켜고 끈다(`rtk_bridge`, `rtk_control`).
- 실행 위치: **Pi5 실기**(`~/nomad_ws`). 실행: `scripts/pi5/run_gnss.sh`, 설정 `config/pi5/gnss_receiver.yaml`.
- 배포 근거(로컬 사본 기준, 보드 대조 전): 11-13 00:3x Pi5 `~/nomad_ws` 반영(빌드 rc=0). 11-17 01:12 HDOP 수정 반영, 보드 `receiver_node.cpp` sha256 `92a7f246…` = 이 폴더 파일과 같음.
- 출처: `관련자료/보드코드_읽기_20261111/수정본_GNSS_20261112/nomad_gnss` (복사, `.before_hdop_20261117` 백업 제외).
- `include/nomad_gnss/json.hpp`는 직접 작성한 최소 JSON(외부 라이브러리 아님).
- 빌드: `colcon build --packages-select nomad_gnss_msgs nomad_gnss` (의존: `nomad_interfaces`의 `GnssQuality.msg`, `nomad_gnss_msgs`, OpenSSL). Pi5에서는 `--cmake-args -DCMAKE_BUILD_TYPE=Release "-DCMAKE_CXX_FLAGS=-include cstdint -Wno-error"`로 빌드했다.
- 시험: `test/`(test_ubx, test_rtk, receiver_scenario, 가짜 F9P).

## 공개용으로 바꾼 것
- `include/nomad_gnss/rtk.hpp`: NTRIP 기본 `username`/`password`를 `""`로 비움(원본에는 공개 VRS 기본 계정이 있었음). 실제 계정은 GUI가 SSH stdin으로 넘긴다. 이 때문에 원본 sha256(`9bf48734…`)과 다르다(현재 `cc58c3d8…`).

## 상태·미확인
- 보드에는 GUI RTK 창용 옛 Python 중계(`nomad_gnss/{__init__,rtk_control}.py`)가 남아 있다(보드는 C/C++ 원칙이라 여기에는 넣지 않음).
- 11-17 이후 Pi5를 다시 읽지 못했다(11-21 접속 실패, 11-26 보드 꺼짐).

## 빌드 주의 (2026-12-01 노트북 확인)
이 브랜치(`feat/local`)에 이미 있는 `src/nomad_interfaces`(10월 판)에는 `GnssQuality.msg`가 없어 이대로는 빌드가 실패한다(`nomad_interfaces/msg/gnss_quality.hpp` 없음). Pi5 11-11 사본의 `nomad_interfaces`(GnssQuality·PlanningCostLayers 포함)로 바꾸면 노트북 Jazzy에서 빌드·테스트가 통과했다. `nomad_interfaces`는 팀 공용이라 이번에 바꾸지 않았다 — 정리 방법은 결정 필요.
