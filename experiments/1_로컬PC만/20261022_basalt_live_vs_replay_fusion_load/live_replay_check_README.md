# Basalt 단독 / GNSS 융합 부하 대조

## 결과

2026-10-22, 맵2 순환 2바퀴 200.479 m. 신규 라이브 주행 1회와 그 센서 데이터를 사용한 각 조건 1회 재생.

| 같은 평가 시점 1,742개 | 3D ATE RMSE (m) | 평균 CPU (%) | 평균 PSS (MiB) |
|---|---:|---:|---:|
| Basalt 단독 | 0.174632 | 277.48 | 148.44 |
| 융합 동시 실행 중 Basalt 원출력 | 0.174942 | 268.32 | 146.27 |
| 융합기 + 어댑터 프로세스 트리 | — | 56.31 | 79.20 |
| Basalt + 융합 전체 / 최종 융합 궤적 | 0.188427 | 324.62 | 225.48 |

- CPU 100%는 논리 코어 하나. CPU/PSS는 실행에 필요한 런처를 포함한 해당 프로세스 트리. Gazebo·bag player·시험용 기록기 CPU는 위 수치에서 제외. 합계는 모듈별 평균의 합.
- 왼쪽 광학 카메라 기준, 공통 GT 5Hz, 출력 gap 0.3초 이하만 보간. 각 궤적을 전체 공통 GT 구간에 사후 SE(3) 정렬, scale=1. 온라인 전역 정확도 지표와 구별.
- Basalt 단독과 동시 실행의 원출력: 동일 타임스탬프 11,411개, 위치 차이 RMSE 1.053 mm / 최대 2.308 mm.
- 라이브와 단독 재생 원출력: 공통 11,381개, 위치 차이 RMSE 5.46e-8 m / 최대 1.66e-7 m.
- Basalt 출력 sim-time 지연 중앙값 11.67 → 13.33 ms, p95 둘 다 약20 ms. 네트워크·실물 센서 end-to-end 지연이 아님.
- 융합 solve 기록637회: 중앙값1.465 / p95 2.687 / 최대3.967 ms. 설정 상한50 ms. 수렴 여부·반복 횟수는 별도 계측하지 않아 완전 수렴 보장 주장 없음.
- 이번에는 이미 좋은 VIO 궤적에 GNSS를 결합해 사후 ATE가 소폭 증가했고, 최종 출력의 단기 흔들림도 증가. 융합이 항상 정확도를 개선한다는 근거로 사용하면 안 됨.
- 라이브 RTF 0.5517. 재생 카메라 시각 RTF는 양쪽 약1.000001. 해당 라이브가 실시간 1배속 성능을 만족했다는 의미가 아님.

## 해석

이번 입력에서는 라이브/재생 또는 융합 동시 실행 부하 때문에 Basalt가 크게 나빠진 현상이 재현되지 않았다. 새 라이브 자체의 전체 평가 ATE도0.17935m로 기존 일반 주행0.20084m 수준이다. 이전 융합 회차의 낮은 성능을 연산 부하나 시간 제한 때문이라고 확정할 근거는 없다. 초기 운동 차이는 확인했지만 초기화·중력·바이어스 중 어느 것이 원인인지는 확정하지 못했다. 각 조건1회이므로 반복 편차나 라즈베리 성능으로 일반화하지 않는다.

Basalt 설정은 max_iterations7 / enforce_realtimefalse이며, 사용 중인 sqrt_keypoint_vio 최적화는 반복·수렴·LM damping 조건으로 종료한다. 벽시계 제한으로 중단하는 경로는 확인되지 않았다. 외부 Ceres 융합기는 solver_time_s0.05/max_iterations10으로 별도 제한한다.

## 입력과 통제 범위

- 라이브에서 양안·IMU·clock·odom bag과 VIO/융합/GT 기록을 동시 저장.
- 영상·IMU 직렬화 payload를 변경하지 않고 재생 인덱스만 센서 헤더/clock 시각으로 정렬.
- 라이브의 최초 초기화 영상12.771661558초부터 두 조건 모두 재생. IMU는 1초 사전 버퍼 포함.
- 기록기 수신 카메라는 양쪽 각11,411장. IMU 기록기는 단독75,514/융합75,461개이며 융합 기록기의 수신 시작이11.77166→12.02666초로 늦다. 첫 영상 이전 사전 버퍼 구간의 수신 시작 차이가 있으므로 모든 구독자가 동일 메시지를 전부 수신했다고 단정하지 않는다. 최초 초기화 영상은 양쪽 동일하고 출력은 위 mm 수준 차이.
- GNSS는 라이브 gnss.csv의 잡음 포함 ENU 위치를 동일 시각의 NavSatFix로 복원. 새 난수 추출 없음. RTK_FIXED 품질/σ0.5m 공분산을 프로파일대로 생성. 원본 NavSatFix/quality CDR 복사와는 다름. GNSS 3초 바이어스2회 포함.
- 재생 비교는 자동 재시작을 꺼서 VIO 입력 구간 변동을 막음. VIO 실패 복구 정책을 검증한 시험이 아님. 기본 config 변경 없음.
- 첫 융합 재생은 player에 nomad_interfaces 환경이 없어 quality 토픽이 제외됨. setup_failed_quality_topic에 보존하고 최종 비교에서 제외. player overlay 수정 후 융합 조건만 재실행.

## 파일

- [궤적·오차](results/basalt/결과_궤적과오차.png)
- [CPU·메모리](results/basalt/결과_CPU_메모리.png)
- [평가 수치](results/basalt/comparison.json), [입력·출력 대조](results/basalt/checks.json)
- live_record: 라이브 Basalt 원출력 및 수신 통계
- VIO_only: 단독 재생 출력·config·CPU/PSS·지연 CSV
- VIO_plus_fusion: 융합 재생의 Basalt 원출력·최종 fused.tum·상태 로그·CPU/PSS·지연 CSV
- sensor_bag: 라이브 원본 / timed_bag: 센서시각 인덱스 캐시 / paired_bag: 초기 영상 시점 통일·GNSS 복원 재생용

## 실제 실행

프로젝트 작업 폴더에서 실행했다. 아래 runner는 기존 결과 폴더가 있으면 덮어쓰지 않고 중단한다. 새로운 시험은 별도 결과 경로로 준비해야 한다.

```bash
python3 localization_dev/live_replay_check/run_live.py
# Gazebo + Basalt + GNSS + 융합 + 주행 및 센서 bag 기록
source /opt/ros/jazzy/setup.bash
source /home/user/nomad_ws/install/local_setup.bash
python3 localization_dev/live_replay_check/paired_replay.py
# 라이브 완료 대기 → 입력 준비 → 단독/융합 재생 → 평가
# 실제 quality 토픽 환경 수정 후에는 resume_paired.py로 융합 조건만 재실행했다.
python3 localization_dev/live_replay_check/plot_final.py
```

원본 코드·기본 설정·PPT·Notion·Git 변경 없음. 시험 종료 후 소유 Gazebo/Basalt/융합 프로세스 잔존 없음 확인.
