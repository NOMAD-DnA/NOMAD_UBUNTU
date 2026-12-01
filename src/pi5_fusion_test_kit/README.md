# Pi5 시험 융합기(window_xy) 키트 — 2026-11-17

VIO 시험기(바탕화면 "NOMAD VIO 시험기 (로컬)")의 "Pi5 융합기 → 시험판" 버튼이 쓰는 Pi5 쪽 파일.

- 시험판: 융합기 `gnss_fusion_mode: window_xy` — VIO 좌표 기준 출력, 좋은 GNSS 쌍(hAcc ≤ 3 m, 10쌍, 5 m 이상, 정렬 각 오차 ≤ 3°)으로 초기 yaw 정렬 후 GNSS x·y를 최적화에 넣음(σ = 수신기 hAcc, 하한 0.5 m), z는 VIO 그대로. VIO가 죽었을 때 IMU 대체는 아직 없음.
- Pi5 설치 위치: 키트 `~/nomad_fusion_test_kit`, 빌드 `~/nomad_fusion_test_ws` (기존 `~/nomad_ws` 설치본·설정은 그대로).
- 설치(한 번): 키트를 Pi5 `~/nomad_fusion_test_kit`에 복사 후 `bash ~/nomad_fusion_test_kit/build_on_pi5.sh ~/nomad_fusion_test_kit`
  - 보드 `fusion_node.cpp`가 출발점(11-13 판, sha 5dcc1791…)과 다르면 빌드하지 않고 멈춘다.
- 전환: 운영 GUI로 시험 시작 후 `fusion_test_swap.sh on|off|status` (VIO 시험기 버튼이 실행). 원래 인자·환경 그대로 바이너리·모드만 바꾸고 `fusion.pid`를 갱신 → GUI 시험 정지 그대로 동작.
- 2026-11-17 00:09 Pi5(user@<PI5_IP>)에 설치·빌드 완료(2분 17초).
