# jetson_recording — Jetson 센서 원본 녹화

- 무엇: 센서만 켜고(VIO 없이) rosbag2로 원본을 녹화한다. 노트북에서 나중에 VIO·매퍼를 재현하기 위한 것. `start_sensors.sh` → `record.sh <장면>` → `stop_record.sh` → `stop_sensors.sh`, 상태 `status.sh`.
- 실행 위치: **Jetson 실기** `/mnt/ssd/ws/recording/`. 규칙·주의(시계 확인, 녹화 중 Pi5·유선 연결 금지, SSD 확인)는 `SSD_README.md`(Jetson `/mnt/ssd/README.md` 사본).
- `trim_bag.py`, `extract_final.py`: 노트북에서 bag을 자르고 정리하는 Python 도구.
- 근거: 11-14 설치·30초 시험(OAK IMU 199 Hz, 좌우 10 Hz). 녹화기는 대기열을 고친 rosbag2 소스 빌드를 쓴다(`external/patches/README.md`).
- 출처: `관련자료/센서녹화_20261114/` (Jetson 사본 `보드코드_20261114/jetson/ssd_ws_recording`과 md5 7개 같음, 11-14).
- 미확인: 18일 녹화에는 `/gps/fix`, `/gps/quality`가 있었지만 **이 사본의 `record.sh`에는 `/gps` 토픽이 없다**. Jetson 실제본과 다를 수 있다(작업 기록 4841행, 보드 미확인).
- 공개용으로 바꾼 것: `SSD_README.md`의 SSD 이름표를 `<SSD_LABEL>`로 바꿈.
- 뺀 것: `녹화/`, `시험녹화/`, `실외시험_20261117/`(bag), `qos_overrides.yaml`(pybind 불일치로 안 씀).
