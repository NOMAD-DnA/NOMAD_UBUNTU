# nomad_front_recorder — Pi5 전방 녹화 (C++)

- 무엇: Jetson OAK가 보낸 컬러 JPEG(`/oak/color/image/compressed`)를 다시 압축하지 않고 `.mjpeg`로 저장한다.
- 실행 위치: **Pi5 실기**.
- 배포 근거: 11-11 21:10 compressed 모드 Pi5 설치, Pi5 시나리오 29 PASS, 실제 1997프레임 녹화 누락 0(작업 기록). **보드 설치본 해시 기록은 없다** — 이 사본이 최종이라는 것은 추정.
- 출처: `관련자료/보드코드_읽기_20261111/수정본_전방녹화_20261111/nomad_front_recorder` (`.bak`, `gui_before*`, 영상 제외).
- 빌드: `colcon build --packages-select nomad_front_recorder`. 시험: `test/run_recorder_scenario.sh`.
