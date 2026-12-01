# config/pi5 — Pi5 실행 설정

실행 위치: **Pi5 실기** `~/nomad_ws/config/`. 기준은 로컬 사본이며 보드 대조 전이다(보드 꺼짐).

| 파일 | 출처 | sha256 앞 8자리 | 비고 |
|---|---|---|---|
| `basalt_vio_config.json` | 11-11 Pi5 사본 `보드코드_읽기_20261111/pi5/config` | 8ff299cf | 이후 변경 기록 없음 |
| `oak_basalt_calib.json` | `NOMAD_센서녹화/20261116/…/case_p249/calib/` | 48564fc4 | **+2.49° pitch 보정판**. 11-16 10:0x Pi5 교체(a88c→4856), 11-17 00:40 실행 중 사용 확인 |
| `fusion_independent.yaml` | 아래 "추정 재구성" | 15e5ae66 | **보드 최종본 928ed33a와 대조 전** |
| `oak_fastdds_wired.xml` | 11-11 Pi5 사본 | 067c83a2(주소 치환 후) | 내부 주소를 자리표시자로 바꿈 |
| `oak_stereo.yaml` | 11-11 Pi5 사본 | be65d763 | 옛 Pi 직결 depthai-ros 경로용으로 보임(추정) |
| `gnss_receiver.yaml` | 11-11 Pi5 사본 | bda57c6a | 11-13 C++ 수신기 배포 때 백업만 기록됨. 이후 바뀌었는지 미확인 |
| `basalt_oak.launch.py` | 11-11 Pi5 사본 | 56e49c0f | 현재 운영은 `scripts/pi5/run_basalt_cpp.sh`로 실행 |

뺀 것: 11-11 사본의 옛 `fusion_independent.yaml`(741091dd), 보정 전 `oak_basalt_calib.json`(a88c).

## fusion_independent.yaml — 추정 재구성
보드 최종본(sha256 `928ed33a…`)은 노트북에 사본이 없다. 아래처럼 다시 만들었고, 바이트 단위로 같은지 확인할 수 없다. 로그에 적힌 중간본 `46d1ff9f…`도 몇 가지 줄 배치로 맞춰 봤지만 해시가 맞지 않았다.

| 단계 | 내용 | 근거 |
|---|---|---|
| 바탕 | 11-11 보드 사본 `수정본_VIO감지_20261111/config/fusion_independent.yaml` (sha256 `c444ef44…`) | 로그기록.md 3198행: 11-13 배포 직전 보드 설정 sha `c444ef44…` |
| 추가 1 | 끝에 `gnss_fusion_mode: drift_correction`, `signal_quality_topic: /gps/signal_quality`, `gnss_position_fallback: false` | 로그기록.md 3201행(11-13 00:3x, 결과 sha `46d1ff9f…`) |
| 변경 2 | `antenna_in_imu: [0.003, 0.11, 0.274]`, `antenna_offset_confirmed: true` (원래 `[0,0,0]`, `false`) | 로그기록.md 3229행(11-13, 결과 sha `928ed33a…`, "근거 주석: 팀원 CAD + 줄자 대략, ±3 cm") |

- 주석 문구, 줄 위치, 빈 줄은 보드 원본과 다를 수 있다(`[재구성 11-13]` 표시 줄과 머리 주석은 이번에 넣은 것).
- 11-13 이후 보드 운영 설정을 바꾼 기록은 찾지 못했다. 보드를 켜면 원본을 읽어 대조해야 한다.
- `publish_hz`, `solve_hz`는 코드 설정값 그대로 두었다(바꾸려면 별도 승인). 문서 표기는 Basalt VIO 10 Hz · 최적화 10 Hz · 위치 출력 10 Hz · GNSS 1 Hz.

## 공개용으로 바꾼 것
`oak_fastdds_wired.xml`의 내부 주소를 바꿨다. 실제 값은 각자 망에 맞게 넣는다.
| 자리표시자 | 뜻 |
|---|---|
| `<PI5_WIRED_IP>` | Pi5 유선(Jetson↔Pi5 전용) 주소 |
| `<PI5_WIFI_IP>` | Pi5 무선 주소 |
| `<JETSON_WIRED_IP>` | Jetson 유선 주소(상대 피어) |
| `<PEER_WIFI_IP>` | 무선 쪽 상대 피어(Jetson으로 추정, 미확인) |
