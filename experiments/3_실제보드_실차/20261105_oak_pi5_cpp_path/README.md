# OAK→Pi5 VIO C/C++ 경로 실기 연결(nomad_oak_cpp, nomad_vio_session)

| 항목 | 내용 |
|---|---|
| 분류 | `3_실제보드_실차` (실제 보드·실차) |
| 날짜 | 2026-11-05~11-06 (KST) |
| 언급한 기록 | GPT/Codex · 컴퓨터 파일 |

## 목적
Python 병목 없이 영상 10 Hz·IMU 200 Hz가 VIO까지 가는지.

## 어디서 · 어떤 데이터
Jetson(DepthAI 2.29 C++ 발행) → 유선 → Pi5(Basalt C++ 노드 + C++ 세션 기록기).

## 코드 판
nomad_oak_cpp, nomad_vio_session(11-05판, 이 저장소 `legacy/nomad_vio_session`), 셸 4개

## 방법
### 실제 실행 이력(기록 기준)
실시간 실행, 11-06 오전 재개·시험 종료 버튼 추가.

### 재현용 명령(이번에 실행하지 않음, 참고용)
```
# Pi5 (이 저장소 scripts/pi5)
bash scripts/pi5/run_vio_cpp.sh
```

## 결과 수치
- 영상 약 9.9 Hz, IMU 199.4 Hz, 최대 간격 0.1006 / 0.0056 s, 역행 0
- Basalt VIO 약 9.8~9.9 Hz, overflow 0
- 11-05 live 1227포즈, 11-06 세션 2566·3396·403포즈 보존

## 결론 · 한계
현재 OAK→Pi5 경로의 출발점. tar.gz 로그(보드 내부 주소 포함 가능)는 복사하지 않음.

## 원자료 위치(업로드 안 함)
Pi5 `vio_cpp_20261105_192318_48318` 등, Jetson `oak_cpp_20261105_191931` 등, 노트북 `관련자료/OAK_CPP_20261105/확인결과`(1.3 MB)

## 이 폴더의 파일
작은 결과 파일만 복사했다(각 1 MB 미만). 원본은 그대로 두었다.

| 파일 | 원본 경로 | 비고 |
|---|---|---|
| `live_ready.json` | `관련자료/OAK_CPP_20261105/확인결과/20261105_cpp/live_ready.json` |  |
| `live_ready.png` | `관련자료/OAK_CPP_20261105/확인결과/20261105_cpp/live_ready.png` |  |
| `session_state.json` | `관련자료/OAK_CPP_20261105/확인결과/20261105_cpp/cpp_integration_20261105_192225/session_state.json` |  |
| `button_stopped_confirmed.json` | `관련자료/OAK_CPP_20261105/확인결과/20261106_cpp/button_stopped_confirmed.json` |  |

## 근거 기록
- log/NOMAD_모듈통합_리팩토링/로그기록.md 769~849행
- log/색인.md 353~365행

경로는 작성자 노트북 기준이다(`log/…`, `관련자료/…`는 프로젝트 폴더 안). 이 저장소에는 없다.
