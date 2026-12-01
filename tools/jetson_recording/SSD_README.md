# Jetson SSD 사용 규칙 (`/mnt/ssd`) — 2026-11-14 사용자 지정

**이 SSD는 사용자 개인 장비다. 프로젝트가 끝나면 뺀다.** 모든 사람·에이전트는 Jetson에서 큰 파일을 쓰기 전에 이 문서를 따른다.

## 왜
- Jetson 내장 플래시(eMMC, `/`)는 14 GB이고 OS가 대부분을 차지한다(2026-11-14 기준 94% 사용, 남은 공간 약 920 MB).
- 2026-11-14 재생 실험 결과(실행당 최대 170 MB)를 홈에 쓰다가 **루트가 100% 찼던 사고**가 있었다.

## 장치
| 항목 | 값 |
|---|---|
| 장치 | NVMe SSD (SK hynix SHGP31-500GM), Jetson 뒷면 M.2 슬롯 `nvme0n1p1` |
| 파일시스템 | ext4, 이름표 `<SSD_LABEL>` |
| 마운트 | `/mnt/ssd` (fstab: `LABEL=<SSD_LABEL> /mnt/ssd ext4 defaults,noatime,nofail 0 2`) |
| 속도(측정) | 쓰기 222 MB/s, 읽기 1.8 GB/s (내장 플래시보다 빠름) |

## 규칙
1. **쓰기 전에 `findmnt /mnt/ssd`로 SSD가 있는지 확인한다. 없으면 멈춘다.** 내장 플래시(`~`, `/tmp`)로 대신 쓰지 않는다.
2. 큰 작업 전 `df -h /mnt/ssd`로 남은 공간을 본다.
3. 결과물(녹화·재생·실험·로그·빌드 산출물·임시 파일)은 전부 SSD에 둔다. 내장 플래시에 새로 쓰지 않는다.
4. ROS 로그·임시 폴더도 SSD로: `ROS_LOG_DIR=/mnt/ssd/...`, `TMPDIR=/mnt/ssd/tmp`.
5. Jetson `/dev/shm`은 ssh 세션이 끝나면 지워질 수 있다(2026-11-14 결과 소실, 추정 원인 logind). 결과 저장에 쓰지 않는다.
6. sudo는 사용자가 직접 실행한다(비밀번호 필요).

## 폴더
```
/mnt/ssd/
├── README.md            이 문서
├── nomad/               NOMAD 작업 폴더 이사 위치 (아래 "이사" 참조)
├── ws/                  실험용 코드·빌드
│   ├── rosbag2_ws/      rosbag2 humble overlay (ros2 bag), source_versions.txt
│   └── recording/       센서 녹화 스크립트
├── bags/                녹화 원본  <날짜_시각>_<장면>/
├── replay/              재생 결과
├── experiments/         그 밖의 실험 결과, sensor_runs/(센서 기동 로그)
├── ros_log/, tmp/
```

## NOMAD 작업 폴더 이사 (2026-11-14 사용자 승인)
- `~/nomad_ws`, `~/nomad_mapper2_ws`, `~/nomad_terrain_ws`, `~/nomad_planning_ws`, `~/nomad_gridmap_ws`, `~/nomad_replay_20261113`, `~/segformer_woomyeon`, `~/segformer_runtime`, `~/models`, `~/old_work` 등은 `/mnt/ssd/nomad/` 아래에 있고, **원래 자리에는 SSD를 가리키는 심볼릭 링크**가 있다. GUI 시작 스크립트와 빌드 경로는 바꾸지 않았다.
- 플래시에 남긴 것: `~/sdk`(ZED·OAK·라이다 SDK, `/usr/local/zed`가 여기를 가리킴, OAK 실행 스크립트가 직접 사용), `~/nomad_settings`, Wi-Fi 드라이버 소스, 숨김 설정 폴더.
- **이사 후에는 SSD가 없으면 GUI 시험이 돌지 않는다.**
- **SSD를 빼기 전에(프로젝트 종료)** 반드시 `/mnt/ssd/nomad/restore_to_emmc.sh`로 작업 폴더를 플래시로 되돌린다. 그냥 빼면 링크만 남는다.

## SSD 제거 절차 (프로젝트 종료 때, 반드시 이 순서)
2026-11-14 이후 NOMAD 작업 폴더는 **SSD에만 있다**(플래시 원본은 체크섬 확인 후 삭제함). SSD를 그냥 빼면 `~/nomad_ws` 등이 끊어진 링크가 되어 GUI 시험이 돌지 않는다.
1. 녹화·시험이 모두 멈춘 상태인지 확인: `bash /mnt/ssd/ws/recording/status.sh`
2. 녹화 bag·재생 결과(`/mnt/ssd/bags`, `replay`, `experiments`)를 노트북 등으로 먼저 옮긴다(플래시로는 되돌리지 않음, 용량 부족).
3. 미리보기: `bash /mnt/ssd/nomad/restore_to_emmc.sh` → 필요 용량과 플래시 남은 공간 확인(작업 폴더 약 2.2 GB, 2026-11-14 기준 플래시 여유 3.1 GB).
4. 실제 되돌리기: `bash /mnt/ssd/nomad/restore_to_emmc.sh --apply` → `~/nomad_ws` 등이 링크가 아니라 실제 폴더가 됨(`ls -l ~`로 확인).
5. 시험 한 번 확인(GUI Start 또는 격리 도메인 매퍼 기동).
6. `sudo poweroff` → 전원 분리 → SSD 제거 → 전원 연결.
7. fstab의 `LABEL=<SSD_LABEL> ... nofail` 줄은 남겨도 부팅된다(지우려면 `sudo nano /etc/fstab`).
- rosbag2(`/mnt/ssd/ws/rosbag2_ws`)와 녹화 스크립트는 SSD와 함께 사라진다(필요하면 다시 빌드).

## 센서 녹화 (VIO·매퍼 없이 원본만, 노트북에서 재현용)
순서: **시계 확인 → 센서 켜기 → 녹화 → 녹화 끝 → 센서 끄기**
```bash
date -u                                              # 노트북과 비교. Jetson은 재부팅하면 2024년으로 돌아감
bash /mnt/ssd/ws/recording/start_sensors.sh          # OAK·ZED·라이다·의미분할·OAK 점군 (GUI 시작 스크립트의 센서 단계와 같은 명령)
bash /mnt/ssd/ws/recording/record.sh <장면이름>        # 예: 강의실전체
bash /mnt/ssd/ws/recording/status.sh                 # 녹화 중 상태
bash /mnt/ssd/ws/recording/stop_record.sh            # 반드시 이걸로 끝냄(SIGINT → metadata.yaml)
bash /mnt/ssd/ws/recording/stop_sensors.sh
```
- 결과: `/mnt/ssd/bags/<날짜_시각>_<장면>/bag/`(sqlite3, 120초마다 분할), `calib/`(VIO·매퍼용 보정·설정 사본), `topics.txt`, `bag_info.txt`.
- 예상 용량: 약 20 MB/s, 시간당 약 72 GB, 435 GB면 약 6시간(추정).
- **녹화 중에는 Pi5나 유선을 연결하지 않는다.** chrony가 Pi5만 시간원으로 갖고 있어, 연결되는 순간 시계가 step되면 OAK(시작 시각 고정)와 ZED·라이다(현재 시각)의 시간축이 어긋날 수 있다(추정).
- GUI 시험과 동시에 쓰지 않는다(센서 중복 기동은 스크립트가 거부).
- 녹화 토픽은 `topics.txt`의 명시 목록이다. `-a`(전체)는 ZED가 안 쓰는 영상 14종까지 만들어 부하가 커지므로 쓰지 않는다.

## 시험 녹화 결과 (2026-11-14, 36초, 670 MB)
| 토픽 | 실제 Hz | 최대 간격 | 판정 |
|---|---|---|---|
| OAK IMU | 199.2 | 30 ms | 손실 거의 없음 |
| OAK 흑백 좌·우 | 10.00 | 100 ms | 손실 없음 |
| ZED 영상 | 3.33 | 336 ms | 손실 없음 |
| 라이다 /scan | 4.94 | 396 ms | 가끔 1장 빠짐(약 5%) |
- 녹화기 CPU 약 93%(1코어), 메모리 68 MB, 보드 온도 64°C. 노트북 Jazzy에서 `ros2 bag info`·읽기 정상.
- 토픽마다 구독이 녹화 시작 후 약 2초 늦게 붙는다. 장면을 시작하기 전 3초 정도 기다린다.
- **ZED IMU 시각 표시가 Jetson 시계보다 약 0.33초 앞선다**(원인 미확인). VIO는 OAK IMU를 쓰므로 영향 없음. ZED IMU를 쓰려면 보정 필요.

## rosbag2 (Jetson에 apt 패키지가 없어 소스 빌드)
- **소스 수정 1곳:** `src/rosbag2/rosbag2_transport/include/rosbag2_transport/qos.hpp` 녹화기 기본 수신 대기열 10 → 200(원본 `qos.hpp.orig`). 대기열 10에서는 영상을 쓰는 동안 OAK IMU의 80%가 버려졌다. `--qos-profile-overrides-path`는 이 Jetson에서 쓸 수 없다(rclpy의 pybind11 v3과 새로 빌드한 rosbag2_py의 v4가 달라 "Unable to cast Python instance to C++ type"으로 종료).
- `/mnt/ssd/ws/rosbag2_ws`: ros2/rosbag2 humble(f4873d0), ros-tooling/keyboard_handler humble, ros2/pybind11_vendor humble. underlay: `/opt/ros/humble/install` + `~/nomad_ws/install`(yaml_cpp_vendor).
- 사용: `source /opt/ros/humble/install/setup.bash; source ~/nomad_ws/install/setup.bash; source /mnt/ssd/ws/rosbag2_ws/install/setup.bash`
- 다시 빌드: `bash /mnt/ssd/ws/rosbag2_ws/build.sh`
