# nomad_vio_session — 11-05 Pi5 VIO 시험 세션 관리 (C++)

- 무엇: Basalt 실행 스크립트를 띄우고 실행 폴더·로그를 관리하던 세션 프로그램(`scripts/pi5/run_vio_cpp.sh`가 실행).
- 실행 위치: **Pi5 실기**(11-05 시험). 11-11 Pi5 사본에 있음.
- 상태: GUI 운영 경로(`start_pi_vio_fusion.sh` → `run_basalt_cpp.sh`)로 대체된 것으로 보이나, 지금도 쓰는지는 확인 안 함(미확인). 그래서 `legacy/`에 두고 `COLCON_IGNORE`를 넣었다. 넣을지 말지는 사용자 판단.
- 출처: `관련자료/보드코드_읽기_20261111/pi5/src/nomad_vio_session`.
