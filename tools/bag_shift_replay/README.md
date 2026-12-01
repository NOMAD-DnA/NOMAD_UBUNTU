# bag_shift_replay — bag 시각 이동 재생 (C++)

- 무엇: rosbag2 sqlite를 직접 읽어 토픽을 원래 간격으로 발행하고, header stamp를 "지금"으로 옮긴다. bag에 `/tf`가 없으면 odometry로 odom→base_link `/tf`를 다시 만든다.
- 실행 위치: 11-13 Jetson 실기(매퍼 재생 비교), 이후 노트북. 이 사본은 노트북판(sqlite를 `find_library`로 찾게 바꿈).
- 용도: 매퍼 평가용이라 위치추정보다 인지 쪽에 가깝다(배치는 결정 필요).
- 출처: `/home/user/nomad_laptop_test_ws/src/nomad_bag_shift_replay` (로그·`.before_*` 제외).
- 빌드: `colcon build --packages-select nomad_bag_shift_replay` (sqlite3 라이브러리 필요).
