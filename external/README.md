# external — 외부 패키지 출처와 우리 수정분

외부 소스는 넣지 않았다. 버전·커밋·라이선스는 `SOURCES.md`, 우리가 고친 부분은 `patches/`에 있다.

| 파일 | 내용 |
|---|---|
| `SOURCES.md` | Basalt·basalt_ros·depthai·rosbag2·grid_map 등 저장소, 커밋, 라이선스, 처리 방법 |
| `patches/basalt_ros_nomad_20261111.patch` | basalt_ros `1264f86` 기준 누적 수정(새 파일 포함) |
| `patches/basalt_core_pi_humble.patch` | Basalt `f4686556` 기준 Pi5/Humble 빌드 변경(`thirdparty/` 변경은 빠짐) |
| `patches/rosbag2/` | rosbag2 humble 버전 기록과 빌드 스크립트. diff 파일은 Jetson SSD에만 있어 아직 없음 |

보드가 꺼져 있어 보드 소스가 위 커밋 + patch와 같은지는 다시 확인하지 못했다(미확인).
