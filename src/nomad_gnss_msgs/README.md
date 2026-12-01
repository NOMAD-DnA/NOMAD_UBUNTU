# nomad_gnss_msgs — GNSS 신호 품질 메시지

- 무엇: `GnssSignalQuality.msg`(위성별 C/N0 등). `nomad_gnss`가 발행하고 `nomad_localization`이 받는다.
- 실행 위치: **Pi5 실기**(`~/nomad_ws`).
- 배포 근거: 11-13 00:3x `nomad_gnss`와 함께 Pi5 빌드 rc=0, 로컬 수정본과 33개 파일 sha 일치(작업 기록). 이후 바뀐 기록 없음.
- 출처: `관련자료/보드코드_읽기_20261111/수정본_GNSS_20261112/nomad_gnss_msgs`.
- 빌드: `colcon build --packages-select nomad_gnss_msgs`.
