# pi5_fusion_test_kit — 융합 시험판 window_xy v3 (COLCON_IGNORE)

같은 폴더 `README.md`는 원본(설치·전환 방법)이다. 내부 주소는 `<PI5_IP>`로 바꿨다.

- 무엇: 운영판(`src/nomad_localization`, 5dcc)에 `gnss_fusion_mode: window_xy`를 더한 시험판(fusion_node sha256 `844ef2c5…`)과 Pi5 설치·전환 스크립트(`build_on_pi5.sh`, `fusion_test_swap.sh` sha256 `adc2b273…`, `peek_status.sh`).
- 실행 위치: **Pi5 실기**의 별도 작업공간 `~/nomad_fusion_test_ws`. 운영 `~/nomad_ws`는 바꾸지 않는다.
- 배포 근거: 11-17 00:09 Pi5 설치·빌드(2분 17초), 00:20~00:35 실제 시험 중 전환 성공(작업 기록). 11-19/11-20 현장 시험 때 시험판이 켜져 있었는지는 기록으로 확정 못 함.
- 출처: 공유폴더 `NOMAD_실물시험앱_20261106/pi5_fusion_test_kit` (노트북 `forks/gnss_windowxy_ws/pi5_kit`과 diff 없음).
- `COLCON_IGNORE`: 운영판과 패키지 이름이 같아 저장소 루트 빌드에서 빼 둔다. Pi5에서는 `build_on_pi5.sh`가 따로 빌드한다.
