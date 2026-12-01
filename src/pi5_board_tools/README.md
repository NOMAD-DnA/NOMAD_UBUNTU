# pi5_board_tools — Pi5 GUI 전달기 monitor_probe (소스만, COLCON_IGNORE)

- 무엇: Pi5에서 ROS 토픽을 읽어 노트북 GUI로 JSONL을 보내는 전달기 `nomad_monitor_probe`. 11-16에 `/fusion/status` 값 상한을 64→160으로 올리고 `viewer_*`, `heading_reset_*`를 먼저 담도록 고친 판.
- 실행 위치: **Pi5 실기** `~/nomad_ws/tools/visual_trial_20261106/` (`run_monitor.sh`가 실행).
- 파일: `monitor_probe/monitor_probe.cpp`(패치본, sha256 `6e9fd91f…`, git blob `b6ade619`), `monitor_probe/monitor_probe.diff`(11-09 배포본 `d7a28deb…` 대비), `CMakeLists.txt`·`test_passthrough.cpp`·`jpeg_metadata.hpp`·`run_monitor.sh`(11-11 Pi5 사본, 패치 대상 아님).
- 배포 근거: 11-16 18:29 Pi5 재빌드 성공, 바이너리 `f0cff0b2…`(작업 기록). 바이너리는 넣지 않음.
- 출처: `관련자료/보드패치_20261116/pi5/monitor_probe/patched/`, `관련자료/보드코드_읽기_20261111/pi5/tools/visual_trial_20261106/`.
- 주의: 공유 GUI(`feat/gui`)의 `board_tools/monitor_probe/monitor_probe.cpp`는 이름은 같지만 Jetson용 판(slope_preview·지자계 포함)이다. 다른 파일이다.
- 빌드(Pi5, 11-16 방식): `~/nomad_ros.sh`와 ws `install/setup.bash`를 source한 뒤 `cmake -S monitor_probe -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_POLICY_VERSION_MINIMUM=3.5 -DNOMAD_MONITOR_WITH_GNSS_QUALITY=ON -DNOMAD_MONITOR_WITH_BASALT_FLOW=ON && cmake --build build --target nomad_monitor_probe --parallel 2`.
- `COLCON_IGNORE`: ament 패키지가 아니라 저장소 루트 colcon 빌드에서 뺀다.
- Pi5 `module_log_tail`(자원 측정) 변경분은 GUI 백업(`feat/gui`) 대상이라 여기 넣지 않았다.
