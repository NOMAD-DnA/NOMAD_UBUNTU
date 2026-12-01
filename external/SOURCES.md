# 외부 패키지 출처

외부 소스는 통째로 넣지 않는다. 버전·커밋과 우리 수정분(patch)만 둔다. 기존 `dev` 방식(`.nomad/vio/sources.json` 고정 커밋 + `.nomad/vio/patches/*.patch`)과 같은 생각이다.

| 이름 | 저장소 | 커밋/버전 | 라이선스 | 우리가 고쳤나 | 처리 |
|---|---|---|---|---|---|
| Basalt 코어(+서브모듈) | https://github.com/berndpfrommer/basalt (branch `cmake_export_libraries`) | `f46865566c2f5fd2f4ccc1f885495caa69e1b446` | BSD-3-Clause (Usenko, Demmel) | 예: 10월 코어 패치(이미 `dev`에 `basalt_core.patch`) + Pi5/Humble 빌드 변경 | 소스 제외. `patches/basalt_core_pi_humble.patch` |
| basalt_ros | https://github.com/berndpfrommer/basalt_ros | `1264f86cfa32ff9dc3be94a295d6bab11d74dd75` | Apache-2.0 | 예: 새 파일 4개 + 변경 13개(VIO health, IMU 시각 보호, 추적 영상 등) | 소스 제외. `patches/basalt_ros_nomad_20261111.patch` |
| basalt_wrapper | https://github.com/berndpfrommer/basalt_wrapper | `5b261f65904de18e10c2bb2a858a82d88ae87cf9` | Apache-2.0 | 아니오(기록 없음) | 제외, 버전만 |
| basalt_vio_msgs | https://github.com/berndpfrommer/basalt_vio_msgs | `8ed58cfb9da18df3fcea8609208375340d0ee1d9` | Apache-2.0 | 아니오 | 제외, 버전만 |
| depthai-core (Jetson, `nomad_oak_cpp`가 씀) | https://github.com/luxonis/depthai-core | v2.29.0, `d6a37a5ba8ba2ee187fabc9208b813db5f75d4a7` | MIT (일반적으로 알려진 값, 로컬 LICENSE 미확인) | 수정 기록 없음 | 제외. Jetson `~/sdk`에 직접 빌드 |
| depthai-core / depthai-ros (Pi5, 옛 직결 경로) | luxonis/depthai-core, luxonis/depthai-ros | `98934d38` / 3.3.0(`9e623b3f`) | MIT(추정) | 빌드 보정 2파일(로직 변경 없음, 작성자 미확인) | 제외. 지금 경로에서는 안 쓰는 것으로 보임(미확인) |
| rosbag2 (Jetson 녹화기) | https://github.com/ros2/rosbag2 (humble) | `f4873d0c75e08e0114496cb8dec080afe009ffc9` (+ keyboard_handler `a80cbfc9…`, pybind11_vendor `06dff083…`) | Apache-2.0 (일반적으로 알려진 값) | 예: 1줄(기본 대기열 10→200) | 소스 제외. `patches/README.md`, `patches/rosbag2/` |
| grid_map | https://github.com/ANYbotics/grid_map (humble) | `d9dbb58` | BSD-3-Clause (ANYbotics) | 아니오 | 제외. 매퍼·노트북 재현용(위치추정 경로 아님) |
| OpenVINS | https://github.com/rpng/open_vins | `69488123ed9362dd44b6f28e7f4680abbff1442b` | GPL-3.0 | 예(10월, 이미 `dev`에 `openvins.patch`) | 추가 업로드 없음. 지금은 안 씀(비교 대상) |
| 시스템 라이브러리 | 패키지 관리자 | Pi5: native Humble(mamba), GCC 15.3, CMake 4.4.5, Ceres 2.2.0 / 노트북: Jazzy, GCC 13.3, Eigen 3.4, Ceres 2.2 | 각자 | 아니오 | 제외. Pi5 OpenCV·Boost 정확한 버전은 미확인 |

- 커밋 근거: 노트북 `~/nomad_ws/src/third_party/vio/*`의 git HEAD(읽기만), 작업 기록(depthai 778행, rosbag2 3713행, grid_map 3246행), `보드코드_읽기_20261111/_board_state/pi5_git_status.txt`.
- 보드가 꺼져 있어 보드 소스가 위 커밋 + patch와 바이트까지 같은지는 다시 확인하지 못했다.
