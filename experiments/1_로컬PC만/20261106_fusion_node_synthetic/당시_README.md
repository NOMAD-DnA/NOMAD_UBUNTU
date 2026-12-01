# 독립 실행 위치추정 모듈

독립 C++ 위치추정 모듈 실행 안내. 실제 센서 캘리는 아직 수행하지 않았다.

Pi5에서 VIO와 융합기를 각각 실행한다. OAK 영상·IMU 발행기는 기존대로 별도 실행한다.

```bash
ROS_DOMAIN_ID=59 bash /home/user/nomad_ws/scripts/run_vio_cpp.sh
```

다른 터미널:

```bash
ROS_DOMAIN_ID=59 bash /home/user/nomad_ws/scripts/run_fusion.sh
```

GNSS를 사용할 때 Pi5의 다른 터미널:

```bash
ROS_DOMAIN_ID=59 bash /home/user/nomad_ws/scripts/run_gnss.sh
```

ZED 영상·지자계·IMU를 사용할 때 Jetson에서:

```bash
ROS_DOMAIN_ID=59 bash /home/nvidia/nomad_ws/scripts/run_zed_sensors.sh
```

- 각 스크립트는 자기 모듈만 실행한다. 종료는 각 터미널의 Ctrl+C다.
- 위 명령은 ROS domain 59로 맞춘다. 기존 셸에 domain 42가 남아 있어도 이 명령대로 실행하면 일치한다. 기존 유선 DDS 설정을 사용한다. 재부팅 후 유선 IP 설정이 필요할 수 있다.
- 기본 설정: Pi5 `/home/user/nomad_ws/config/fusion_independent.yaml`
- 다른 설정: `ROS_DOMAIN_ID=59 NOMAD_FUSION_CONFIG=/절대경로/설정.yaml bash /home/user/nomad_ws/scripts/run_fusion.sh`
- 후단 공통 출력: `/nomad/localization/odometry`, `nav_msgs/msg/Odometry`, 고정 로컬 프레임 `odom`, 차체 기준 `base_link`, 위치 m·자세 quaternion.
- 공통 상태: `/nomad/localization/status`, `nomad_interfaces/msg/ModuleStatus`. 위치·방향 유효 + 차체/IMU 장착 변환 확인 시 READY. 미확인·입력 대기는 WAITING, 비정상 수치는 FAULT다. 상태 유효시간 0.3초.
- 내부 확인용 `/fusion/odometry`는 `fusion_odom`/`oak_imu_frame`을 유지한다. 후단에는 위 공통 출력을 연결한다.
- 융합기 실행 중 로컬 원점을 고정한다. 공통 `odom`과 내부 `fusion_odom`은 같은 로컬 축으로 정의하며 GNSS 보정도 이 출력에 반영한다.
- 속도(twist)는 아직 산출하지 않으며 큰 공분산으로 미제공을 표시한다. pose 공분산도 보정된 posterior가 아닌 보수적 임시값이다.
- `/fusion/local_odometry`는 내부 VIO 기준 좌표계 `fusion_vio_odom`의 상태 확인용이다. GNSS 대체 동작도 반영되므로 VIO 단독 비교 자료는 아니다. VIO 원본은 `/basalt/odom`이다.
- 센서별 상세 진단: `/fusion/status` (내부 DiagnosticArray). 공통 ModuleStatus와 구분한다.
- 입력: `/basalt/odom`, `/gps/fix`, `/gps/quality`, `/zed/zed_node/imu/mag`, `/zed/zed_node/imu/data_raw`
- 차체→IMU 장착값: `base_to_imu_translation_m`은 차체 좌표에서 본 IMU 위치(m), `base_to_imu_quaternion`은 IMU 축을 차체 축으로 옮기는 회전(w,x,y,z)이다. `base_to_imu_extrinsics_confirmed: false`인 동안 공통 출력은 WAITING이며 TF를 발행하지 않는다.
- 장착값 확인 후 융합기가 `base_link → oak_imu_frame` 정적 TF를 제공하고, READY일 때 `odom → base_link` 동적 TF를 제공한다. 같은 TF를 다른 노드와 중복 발행하지 않는다.
- 보정값·장착 회전·안테나 위치는 설정 파일에 분리했다. 현재 `*_confirmed: false`는 미확인 상태다. 지자계가 도착해도 보정 미확인 상태를 정상 전역 방향으로 표시하지 않는다.
- 현재 시험 설정은 `allow_uncalibrated_heading: true`로 유효한 지자계를 초기 방향에 한 번 사용한다. `heading_provisional: true`·GUI ‘임시 방위’로 표시하며, GNSS/VIO 이동에 의한 방향 보정은 계속 가능하다. ZED→OAK 회전은 두 렌즈 전방이 평행하다는 임시 가정의 공장축 변환이다.
- GNSS가 없어도 VIO 로컬 출력으로 시작한다. 유효한 초기 방향이 없으면 0° 초깃값을 사용하고, 전역 방향 미확인 상태를 출력한다.
- 이 소스의 상세 변경·검증 기록은 GPT 작업 폴더 `log/NOMAD_모듈통합_리팩토링/`에 둔다.
