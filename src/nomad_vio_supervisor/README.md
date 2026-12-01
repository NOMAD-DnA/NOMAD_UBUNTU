# nomad_vio_supervisor — VIO 자동 재시작·재개 감시기 (C++)

- 무엇: Basalt `/basalt/health`·출력을 보고 VIO가 멈추거나 비정상이면 정해진 규칙으로 재시작·재개한다.
- 실행 위치: **Pi5 실기**. 노트북 재현(`/home/user/nomad_laptop_test_ws/forks/vio_pi5_ws`)에도 같은 사본이 있다(파일별 sha256 같음).
- 배포 근거: 11-11 14:4x Pi5 colcon 빌드 성공, `supervisor_scenario` 10/10(작업 기록). 이후 바꾼 기록 없음. 보드 대조 전.
- 출처: `관련자료/보드코드_읽기_20261111/수정본_VIO감지_20261111/nomad_vio_supervisor`.
- 빌드: `colcon build --packages-select nomad_vio_supervisor`. 시험: `test/run_supervisor_scenario.sh`(가짜 Basalt `fake_basalt.sh`).
- 다른 브랜치의 `src/nomad_localization/scripts/vio_supervisor.py`(10-12 Python)와는 다른 코드다.
