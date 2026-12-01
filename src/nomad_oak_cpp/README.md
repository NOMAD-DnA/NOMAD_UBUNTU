# nomad_oak_cpp — Jetson OAK 송신기 (C++)

- 무엇: OAK-D에서 흑백 좌우 640x480 10 Hz + IMU(약 200 Hz, `imu_sync`) + 칩 내부 MJPEG 컬러를 받아 유선 DDS로 Pi5에 보낸다.
- 실행 위치: **Jetson 실기**(`~/nomad_ws`). 실행 셸·설정(`run_oak_cpp.sh`, `stop_oak_cpp.sh`, `oak_cpp.yaml`, Jetson용 `oak_fastdds_wired.xml`)은 이미 `dev`·`feat/percep` 루트 `config/`·`scripts/`에 있어 여기 다시 넣지 않았다. 컬러 JPEG 인자 3개는 공유 GUI `remote/start_jetson.sh`가 `-p`로 넘긴다.
- 배포 근거: 11-11 21:10 Jetson 설치(cmake build/install rc=0, ctest 통과). 11-14 Jetson 사본 `oak_publisher.cpp` md5 `c86b9480…` = 이 파일(sha256 `331c1187…`). 11-14 이후 확인 못 함.
- 출처: `관련자료/보드코드_20261114/jetson/nomad_ws/src/nomad_oak_cpp`.
- 의존: depthai-core **v2.29.0**(Jetson `~/sdk`에 직접 빌드, 3.x이면 CMake에서 멈춤). 외부라 소스는 넣지 않음(`external/SOURCES.md`).
- 빌드(Jetson): `colcon build --packages-select nomad_oak_cpp` (CMake가 depthai v2.29 설치를 찾아야 함. 11-11 보드에서 쓴 정확한 인자는 이 폴더에 기록 없음 — 미확인).
