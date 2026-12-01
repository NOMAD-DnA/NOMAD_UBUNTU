# fusion_windowxy_laptop — 융합기 노트북 개발본 v34 (보드 미반영)

- 무엇: 시험판 v3(`src/pi5_fusion_test_kit`, 844e)에서 이어서 고친 `nomad_localization`. v4 지자계 yaw → gnss_gate·ramp → guard/bridge → yaw 고정 → z=VIO → 11-20 후보 규칙 → 11-21 OAK IMU 사전적분까지. `fusion_node.cpp` sha256 `e19a1ad3…`(11-21 22:26).
- 실행 위치: **노트북 전용, 녹화본 재생**(Jetson/Pi5에서 녹화한 bag을 노트북에서 재생). 작업 기록: "11-20 후보 규칙 보드 미반영", 11-21 "Pi5 보드 반영 없음(노트북 시험판만)".
- `fusion_candidate_20261120_args.txt`: 11-20 사용자가 정한 후보 규칙 인자. 사용 `FUSION_ARGS="$(grep -v '^#' fusion_candidate_20261120_args.txt)"`. 최신 소스(v34)에 그대로 맞는지는 확인 안 함(미확인).
- 재생 실행 셸: `tools/laptop_replay/gnss_windowxy/`, 궤적 보기: `tools/laptop_viewer/`.
- 출처: `/home/user/nomad_laptop_test_ws/forks/gnss_windowxy_ws/src/nomad_localization` (+ 같은 작업공간의 args 파일).
- 뺀 것: `fusion_node.cpp.windowxy_v1~v34` 백업, `.orig_drift`, `config/*.bak_*`, `build*.log` 40여 개, build/install/log.
- 설정: `nomad_localization/config/fusion_independent.yaml`의 `publish_hz`·`solve_hz`는 코드 설정값 그대로 둠. 문서 표기는 최적화 10 Hz · 위치 출력 10 Hz.
- 빌드(노트북 Jazzy, 작업공간을 따로 만들어서): `colcon build --packages-select nomad_gnss_msgs nomad_interfaces nomad_localization`. 이 폴더에는 `COLCON_IGNORE`가 있어 저장소 루트 빌드에서는 빠진다(운영판과 이름이 같음).
