# tools — 녹화·재현·보기 도구

실행 위치를 꼭 구분한다.
| 폴더 | 실행 위치 | 내용 |
|---|---|---|
| `jetson_recording/` | **Jetson 실기** | 센서 원본 녹화(VIO 없이) |
| `jetson_ssd/` | **Jetson 실기** | 작업 폴더 SSD 이사·되돌리기 |
| `board_cleanup/` | 노트북 → 보드 ssh | 시험 데이터 정리, SSD 빼기 전 되돌리기 (**실제 보드에서 실행 0회**) |
| `laptop_replay/` | **노트북 전용, 녹화본 재생** | Basalt VIO·융합기 재현 |
| `laptop_viewer/` | **노트북 전용** | 궤적 보기·그림·영상(Python, 시각화용으로 허용) |
| `bag_shift_replay/` | Jetson 실기(11-13) + 노트북 | bag을 현재 시각으로 옮겨 재생(C++) |

공통으로 뺀 것: bag·녹화 폴더, 결과 폴더(`vio_A_*`, `fusion_replay_*`), 생성 영상·html, `*.bak*`, `__pycache__`, `기록_*.txt`.
도구 안의 `/home/user/nomad_laptop_test_ws/...` 같은 절대 경로는 원본 그대로다. 다른 PC에서는 고쳐서 쓴다.
