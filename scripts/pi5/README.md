# scripts/pi5 — Pi5 실행 스크립트

실행 위치: **Pi5 실기**. 보드 경로 `~/nomad_ws/scripts/`, `nomad_ros.sh`는 `~/nomad_ros.sh`.

| 파일 | sha256 앞 8자리 | 근거 |
|---|---|---|
| `run_basalt_cpp.sh` | 3c040afd | 11-16 18:29 보드 적용(6818635→3c040afd), `NOMAD_BASALT_VIO_CONFIG` 한 줄 추가. 출처 `관련자료/보드패치_20261116/pi5/basalt/patched/` |
| `run_fusion.sh` | 024ebd22 | 11-11 사본. 11-13 배포 때 백업만 하고 바꾸지 않음 |
| `run_gnss.sh` | 4dbdf641 | 11-11 사본. 위와 같음 |
| `run_vio_cpp.sh` | 8859fd63 | 11-11 사본. `legacy/nomad_vio_session` 실행용(지금 쓰는지 미확인) |
| `nomad_ros.sh` | e76cde41 | 11-11 사본. Pi5 native Humble(mamba) 환경. `ROS_DOMAIN_ID=42`를 덮어써서 11-17 시험 키트 쪽에서 피해 가도록 고친 일이 있음(이 파일 자체는 바꾼 기록 없음) |

뺀 것: 옛 Python/depthai 경로 `oak_v2_ros.py`, `run_oak.sh`, `run_basalt.sh`, 적용·되돌리기 스크립트.
GUI는 공유 GUI `remote/start_pi_vio_fusion.sh` 등에서 이 스크립트를 부른다(그쪽은 `feat/gui`에 있음).
