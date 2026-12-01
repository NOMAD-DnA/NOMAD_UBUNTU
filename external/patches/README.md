# patches — 외부 패키지 수정분

## basalt_ros_nomad_20261111.patch
- 기준: upstream `1264f86` (노트북 `~/nomad_ws/src/third_party/vio/basalt_ros`에서 `git archive`로 꺼낸 원본).
- 대상: 11-11 Pi5 반영본 `관련자료/보드코드_읽기_20261111/수정본_VIO감지_20261111/basalt_ros`.
- `diff -ruN`, 새 파일 포함(`imu_timestamp_guard.hpp`, `tracking_image_publisher.hpp/.cpp`, `vio_health.hpp`). 10월 패치(`dev`의 `basalt_ros.patch`)까지 누적된 전체 변경이다.
- 적용: basalt_ros 원본 상위 폴더에서 `patch -p1 < basalt_ros_nomad_20261111.patch` (폴더 이름 `basalt_ros`). 이번에 원본 사본에 `--dry-run`으로 적용 확인함.
- 배포 근거: 11-11 14:22 Pi5 반영, `-DBUILD_TESTING=OFF` 빌드 성공, 바이너리에 `/basalt/health` 문자열 확인(작업 기록).

## basalt_core_pi_humble.patch
- 기준: upstream Basalt `f4686556`(위와 같은 방법). 대상: 11-11 Pi5 사본 `보드코드_읽기_20261111/pi5/src/basalt_wrapper/basalt`.
- 바뀐 파일 4개: `CMakeLists.txt`, `src/utils/keypoints.cpp`, `src/vi_estimator/nfr_mapper.cpp`, `src/vi_estimator/sqrt_keypoint_vio.cpp`. 10월 코어 패치 + Pi/Humble 변경(ROS용 라이브러리만 빌드, ARM BRIEF 등)이 섞인 누적본이다.
- **빠진 것**: Pi5 사본에 `thirdparty/`가 없어서 그쪽 변경(10월 패치의 `thirdparty/CMakeLists.txt` 등)은 이 파일에 없다. 보드 백업 파일 `CMakeLists.before_pi.txt`는 뺐다.
- 적용 `--dry-run` 확인함. 실제 빌드는 이번에 하지 않았다.

## rosbag2 (Jetson 녹화기) — 1줄 수정
- 파일: `rosbag2_transport/include/rosbag2_transport/qos.hpp`
- 내용: 녹화기 기본 수신 대기열(depth) **10 → 200**. 15초 시험에서 OAK IMU가 기대의 20%만 녹화된 원인이 기본 대기열 10이었다(작업 기록 11-14).
- Jetson에는 원본이 `qos.hpp.orig`로 남아 있다.
- **diff 파일은 Jetson SSD에만 있음 — 보드에서 받아야 함.** 노트북에는 diff가 없어 여기 patch 파일을 만들지 않았다. 보드를 켜면 `/mnt/ssd/ws/rosbag2_ws/src/rosbag2/rosbag2_transport/include/rosbag2_transport/`에서 `diff -u qos.hpp.orig qos.hpp`로 만든다.
- `rosbag2/source_versions.txt`, `rosbag2/build.sh`: 11-14 Jetson SSD 빌드 기록(노트북 사본 `관련자료/보드코드_20261114/jetson/ssd_ws_rosbag2_meta`). 빌드 로그는 뺐다.
