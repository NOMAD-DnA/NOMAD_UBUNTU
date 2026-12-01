# 위치추정(VIO·GNSS·융합) 업로드 안내

이 문서는 `feat/local`에 새로 올리는 **위치추정 파트** 자료만 설명한다. 기존 Gazebo 시뮬레이션 내용(`README.md`, `run_*.sh`, `src/nomad_gazebo` 등 기존 `src/` 패키지, `.nomad/`)은 **그대로 두었고 고치지 않았다.**

## 1. 범위
- OAK → Pi5 VIO(Basalt), GNSS 수신·RTK 중계, VIO+GNSS 융합기, VIO 감시기, 센서 녹화·노트북 재현 도구.
- 보드에서 직접 도는 코드는 C/C++이다. 노트북에서 궤적을 보는 Python 뷰어만 Python이다.
- 위치추정 주기 표기: **Basalt VIO 10 Hz · 최적화 10 Hz · 위치 출력 10 Hz · GNSS 1 Hz**. 슬라이딩 윈도우 최적화 포즈는 Basalt 자세의 절반(5 Hz, 0.2 s 간격)으로 줄여 사용. 코드 설정값은 바꾸지 않았다.

## 2. 폴더 구성
| 폴더 | 내용 | 실행 위치 |
|---|---|---|
| `src/nomad_gnss/`, `src/nomad_gnss_msgs/` | GNSS 수신기·RTK(NTRIP) 중계(C++) | Pi5 실기 |
| `src/nomad_localization/` | 융합기 **운영판** | Pi5 실기 |
| `src/pi5_fusion_test_kit/` | 융합기 **시험판**(window_xy v3), COLCON_IGNORE | Pi5 실기(시험 때만 바꿔 끼움) |
| `src/nomad_vio_supervisor/` | VIO 끊김 감지·재시작(C++) | Pi5 실기 |
| `src/nomad_front_recorder/` | 전방 영상 녹화(C++), 보드 설치본 해시 기록 없음 | Pi5 실기 |
| `src/nomad_oak_cpp/` | OAK 영상·IMU 송신(C++, depthai 2.29) | Jetson 실기 |
| `src/pi5_board_tools/` | Pi5용 monitor_probe 패치판, COLCON_IGNORE | Pi5 실기 |
| `dev/fusion_windowxy_laptop/` | 융합기 **노트북판**(v4~v34), COLCON_IGNORE | 노트북 전용(녹화본 재생), 보드 미반영 |
| `legacy/nomad_vio_session/` | 11-05 VIO 세션 관리기, 지금 쓰는지 미확인 | — |
| `config/pi5/` | Pi5 VIO·융합·GNSS·DDS 설정, OAK–Basalt 보정(+2.49°) | Pi5 실기 |
| `scripts/pi5/` | Pi5 실행 셸 | Pi5 실기 |
| `tools/` | Jetson 녹화·SSD 이사, 보드 정리, 노트북 재현·뷰어, bag_shift_replay | 각 폴더 README에 적음 |
| `external/` | 외부 패키지 출처와 patch | — |
| `experiments/` | 실험 기록 58건(아래 5절) | — |
| `snapshot_manifest.json` | 새 파일마다 sha256, 원본 경로, 메모 | — |

## 3. 운영판 · 시험판 · 노트북판 구분 (융합기)
| 구분 | 위치 | fusion_node.cpp sha256(앞 8자) | 상태 |
|---|---|---|---|
| 운영판 | `src/nomad_localization/` | `5dcc1791` | Pi5에 설치된 판(로컬 사본 기준) |
| 시험판 window_xy v3 | `src/pi5_fusion_test_kit/` | `844ef2c5` | 11-17 Pi5에 설치해 시험 |
| 노트북판 v34 | `dev/fusion_windowxy_laptop/` | `e19a1ad3` | 노트북 녹화본 재생 전용, **보드 미반영** |

## 4. 외부 패키지 처리
Basalt, basalt_ros, depthai-core, rosbag2 등 외부 소스는 넣지 않았다. 커밋·라이선스는 `external/SOURCES.md`, 우리 수정분은 `external/patches/`에 있다. rosbag2 수정 diff는 Jetson SSD에만 있어 아직 없다.

## 5. 실험 기록 구분 (`experiments/`)
| 폴더 | 뜻 | 건수 |
|---|---|---|
| `1_로컬PC만/` | 노트북(로컬 PC)에서만 진행. 시뮬레이션·합성 입력·단위 시험. 실물 센서를 노트북에 직접 꽂은 2건과 Pi5에서 합성 입력으로 돌린 4건은 표시해 둠 | 13 |
| `2_보드녹화본_노트북재생/` | **실제 라즈베리파이(Pi5) 실험은 녹화본으로 노트북에서 재현.** 보드·차량에서 녹화한 원본을 노트북에서 재생해 판단 | 24 |
| `3_실제보드_실차/` | 실제 보드(Pi5·Jetson)와 차량에서 진행 | 21 |

- 전체 표는 `experiments/README.md`, 기록(GPT 기록·Claude 기록·컴퓨터 파일) 대조는 `experiments/기록_대조표.md`.
- 실험마다 `README.md`에 실행 위치, 실제 실행 이력과 재현용 명령(구분), 결과, 근거 로그 위치를 적었다. bag·영상·`.nomad` 원자료는 올리지 않았다.

## 6. 주의 — 보드 미대조
- **모든 파일은 작성자 노트북의 사본 기준이다. 보드가 꺼져 있어 Pi5·Jetson 실제 파일과 대조하지 않았다.**
- `config/pi5/fusion_independent.yaml`은 로그를 근거로 **추정 재구성**한 것이다. 보드 최종본(sha256 `928ed33a…`)과 다를 수 있다.
- `src/nomad_interfaces`에 Pi5 운영판의 `GnssQuality.msg`만 추가했다(CMakeLists 한 줄, README 절). 다른 메시지는 그대로다. 이걸로 `nomad_gnss`, `nomad_localization`이 빌드된다(노트북 Jazzy 확인).
- `nomad_oak_cpp`는 depthai 2.29가 있어야 빌드된다(노트북에는 없어 빌드 확인 안 됨).

## 7. 공개용으로 바꾼 것
- 내부 IP는 `<PI5_IP>`, `<JETSON_IP>`, `<PI4_IP>`, `<PI5_WIRED_IP>` 같은 자리표시자로 바꿨다. 실제 주소는 보드 환경에 맞게 넣는다.
- NTRIP 기본 계정(`username`, `password`)은 `""`로 비웠다. 실제 계정은 GUI가 실행 때 넘긴다.
- SSD 이름표는 `<SSD_LABEL>`로 바꿨다.
- 복사한 원 기록 중 위치추정 주기 표기는 위 1절 규칙에 맞춰 고쳤다(해당 실험 README에 적음).
- 문서 안의 `/home/user/...`, `log/...` 경로는 작성자 노트북 기준이다. 이 저장소에는 없다.
