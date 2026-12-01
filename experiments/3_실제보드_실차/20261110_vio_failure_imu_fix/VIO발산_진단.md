# 2026-11-10 18:44–18:46 KST — VIO 발산 문의 읽기 결과

현재 확인된 핵심은 **Basalt의 수치 계산 실패 반복**이다. 이번 로그에는 이전 IMU 시각 역행 assertion 종료가 없고, 영상·IMU의 평균 입력 주기는 유지됐다. 수치 실패를 촉발한 근본 원인은 현재 저장된 로그만으로 확정하지 않는다.

## Pi5

- run `/home/user/nomad_ws/log/visual_trial_20261110_183938_22584`, backend 시작18:39:57.727.
- `Numerical failure in backsubstitution` 총883회. 첫 발생은 인접 시각 로그 기준 **18:42:58.067–18:43:08.020** 사이이며 기동 약3분 뒤다. 일부 구간은 약10초 동안100회씩 나온다. 종료 직전까지 반복됐다. 해당 오류 각 줄에 시각이 없으므로 최초 시각을 하나의 정확한 초로 표기하지 않는다.
- VIO 측 입력 평균 영상9.94–10.07Hz, IMU99.27–100.20Hz. abort/assert 및 IMU 역행 거부 로그는 발견되지 않았다. 평균 주기가 정상이어도 개별 입력의 짧은 누락·시각 정합까지 증명하지 않는다.
- VIO/fusion은18:44:32.81–.84에 SIGINT 정상 종료했다. 실제 읽기 첫 시각18:44:42에는 프로세스가 없었다. 로그 조회 중 재시작·종료를 요청한 것은 아니다.
- debug=FALSE, fusion 로그는 종료 한 줄뿐이라 최적화 잔차·바이어스·프레임별 입력·출력 궤적이 없다. 수치 실패의 근본 원인 및 raw/fusion 중 어느 궤적이 먼저 튀었는지 확정할 수 없다.

## Jetson

- run `/home/nvidia/nomad_ws/log/visual_trial_20261110_183943_2697`.
- 초기2표본 뒤 OAK 영상9.96–10.18Hz, IMU99.19–100.39Hz. 스테레오 폐기0/IMU 역순0/큐 드롭0. IMU unbracketed 누적1/rate_skipped4는 별도로 보존한다.
- 5초 요약의 wall-minus-fixed 중앙0.313ms/최대5.118ms, gyro·accel skew0ms. IMU age 중앙6.90ms이며 기동 초반181.6ms 한 표본 및 후반24.5–32.6ms 표본이 있었다. 이 지연과 발산의 인과는 미확정이다.
- OAK는18:44:36 SIGINT→18:44:38 SIGTERM 종료. 요약은 Jetson 발행 정보여서 모든 개별 패킷의 순서·동기·Pi5 도착 지연까지 증명하지 않는다.

## GUI

- 18:44:34 KST에 최신 세션 `20261110_183923_171285/live_state.json`을 읽었을 때 마지막 측정 시각은18:44:32 무렵이고 localization READY/VIO_ONLY였다. GNSS 수신/수용0·최적화 solve0이라 이 실행을 GNSS 위치 보정 중이라고 설명하지 않는다.
- raw VIO 마지막 위치(0.384,7.369,0.350)m, public/fusion(-2.446,12.704,-0.087)m. epoch/reanchors4, rejected_vio4. raw/public은 정렬·재고정 변환이 다르므로 이 두 절대 좌표 차이 자체를 발산량으로 계산하지 않는다.
- 마지막 frontend 특징 수는 왼쪽167/오른쪽15, tracked103/new64다. 단일 시점의 frontend 관측이며 backend 유효 inlier 수나 실패 원인을 나타낸다고 단정하지 않는다.
- 현재 세션 기록은 `recording=null`, 해당 세션 폴더에는 live_state/live_ssh/monitor.log만 있다. 공유 주행기록 최상위에서 `20261110_18*.nomad`는 발견하지 못했다. 이 자료로 전체 궤적·개별 프레임을 소급 재생할 수 있다고 보고하지 않는다.
- 이후 저장한 `gui/latest_state_read.json`은 시험 종료 결과(STOPPED/양쪽 remaining0) 및 상태 만료가 반영된 스냅샷이다. 최초 READY 관측과 종료 뒤 WAITING을 구분한다. monitor.log의 Qt 안내만으로 센서/추정 오류의 원인을 설명하지 않는다.

## 결론·범위

Basalt 수치 실패 반복과 종료 전까지 출력 주기 유지가 동시에 확인됐다. 정상 Hz나 READY 표시는 이번 수치 실패·추정 정확도를 보증하지 않았다. 이전 시각 역행 크래시와 다른 증상이며, 근본 원인을 특징 추적·보정·개별 시각 정합·전달 지연 중 하나로 확정할 자료는 부족하다. 다음 원인 분석에는 실제 양안 입력과 보정/동기 조건의 대조가 필요하다.

사용자 명시 승인 범위인 기존 로그·상태·저장기록 읽기만 수행했다. 기존 SSH helper 사용, 원격 읽기 모두exit0. 새 센서/ROS 구독·모듈·기록기 실행, 코드/설정 변경, 빌드, 재시작·시각/네트워크/구동 명령은 없었다. 이번 분석이 별도 위치 전달 지연이나 반경 변경과의 인과를 확정한 것은 아니다.

원문·실제 셸·한계는 `pi5/관측.md`, `pi5/*.json`, `jetson/분석.md`, `jetson/timing_analysis.json`, `gui/latest_state_read.json`, `gui/recording_files.json`에 보관한다. 인증정보는 저장하지 않았다.
