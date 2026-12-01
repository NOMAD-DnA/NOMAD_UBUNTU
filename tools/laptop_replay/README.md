# laptop_replay — 노트북 녹화본 재현 (보드 아님)

**모두 노트북 전용이다. 보드에 접속하지 않고, Jetson이 녹화한 bag을 노트북에서 재생해 Pi5와 같은 VIO·융합 구성을 돌린다.** 실제 Pi5 실기 결과와 구분해서 읽는다.

| 파일 | 내용 |
|---|---|
| `run_vio_laptop.sh` | 11-14 녹화 bag → Basalt(Pi5와 같은 인자). md5 `cf110d8f…`(최신판) |
| `vio_pi5/run_basalt_laptop.sh` | Pi5 health 판 Basalt를 노트북에서 실행 |
| `vio_pi5/run_fusion_replay_pi5.sh` | Pi5 구성(health 판 Basalt + vio_supervisor) + 융합기(window_xy 사본) 재생 |
| `vio_pi5/run_fusion_only_replay.sh` | 저장된 VIO 출력으로 융합기만 재생 |
| `vio_pi5/empty_fastdds.xml` | 노트북 재생용 빈 DDS 설정 |
| `gnss_windowxy/run_fusion_replay.sh`, `run_fusion_replay_cal.sh` | 녹화 재생 → Basalt → 융합(drift_correction/window_xy) → 실시간 화면 |

- 출처: `/home/user/nomad_laptop_test_ws/tools/`, `forks/vio_pi5_ws/tools/`, `forks/gnss_windowxy_ws/tools/`.
- 노트북 Basalt는 `forks/vio_pi5_ws`의 basalt_ros(Pi5 11-11 사본에서 liblz4 경로만 x86_64로 바꿈)를 쓴다. 그 소스는 외부라 넣지 않았고, 변경분은 `external/patches/basalt_ros_nomad_20261111.patch`로 볼 수 있다.
- 스크립트 안 절대 경로(`/home/user/nomad_laptop_test_ws/...`)는 원본 그대로다.
- 미확인: 11-15 기록에 "프론트엔드 노드가 남는 문제"가 있었는데 고쳐졌는지 확인하지 못했다.
