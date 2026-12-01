# GNSS 소실 구간 비교 실험

2번 야지 맵의 순환·복귀 경로를 새로 주행해 양안 영상·IMU·원시/오류 GNSS·GT·추정 결과를 한 rosbag에 기록한다. GNSS는 기존 측정 후처리 노드의 시간 이벤트로 무효화하며, 건물의 전파 차폐를 계산하는 시험은 아니다.

## 파일

- `run_once.py`: 독립 ROS domain/Gazebo partition에서 한 번 실행하고 소유 프로세스만 종료.
- `drive.py`, `route.csv`: 반복 가능한 주행·궤적/상태 기록. GT는 시험 경로를 따라가기 위한 제어와 평가에 사용한다. 융합기에는 전달하지 않는다.
- `imu_integrate.py`: 녹화된 IMU의 각속도·specific force를 중점 적분. 중력을 제거하고 위치·속도·자세를 전파한다.
- `report.py`: 안테나 원점으로 통일한 궤적·수평/3D 오차·소실/재수신 지표.
- `results/basalt/`: 이 시험의 원본 bag, 설정 사본, 추정 파일, 상태, 최종 보고서.

## 비교 조건

1. Ours: 실제 통합 Ceres GNSS–Basalt 외부 융합 출력.
2. VIO: 같은 주행의 Basalt 출력에 최초 온라인 GNSS 전역 정렬을 고정. 이후 GNSS 보정이나 전체 GT에 대한 사후 정렬을 하지 않는다.
3. GNSS: 유효한 위치 관측만 표시한다. NO_FIX 구간을 보간하거나 연결하지 않는다.
4. IMU: 첫 GT 위치·전체 자세, 초기 속도 0을 주는 진단 기준선이다. 초기 정지 3초의 평균 gyro bias를 빼며, 이후 GT/GNSS/VIO 보정·ZUPT는 없다.

GT는 Gazebo `/odom`의 base pose에 안테나 레버암 `(0, 0, 0.45) m`를 적용한다. IMU 원점 출력은 `(-0.46, 0, 0.16) m`를 자세로 회전시켜 안테나점으로 변환한다.

## 분석 재현

프로젝트 폴더에서 실행한다. 아래 명령은 재현 안내이며 실제 실행·성공 여부는 `log/GPS_융합/로그기록.md`와 결과 JSON을 확인한다.

```bash
source /home/user/nomad_ws/.nomad/env.sh
python3 localization_dev/gnss_outage_20261025/imu_integrate.py \
  --bag /home/user/samba/shared/local/GNSS_VIO_융합/GPS_소실_구간/rosbag \
  --gt localization_dev/gnss_outage_20261025/results/basalt/gt_base.tum \
  --out localization_dev/gnss_outage_20261025/results/basalt
python3 localization_dev/gnss_outage_20261025/report.py \
  localization_dev/gnss_outage_20261025/results/basalt
```

새 주행은 `python3 localization_dev/gnss_outage_20261025/run_once.py`. 기존 결과가 있으면 덮어쓰지 않고 중단한다. 새 결과 경로를 정해 분리한 후 실행한다. 기본 NOMAD 소스·맵·설정은 수정하지 않는다.

## 해석 범위

이번 조건 한 번의 주행이다. 노트북 실시간 처리 성능·실물 F9P 수신 성능·반복 재현성 시험이 아니다. RTF와 입력 조건은 `capture.json`, `environment.json`, `scenario.json`, `gnss.yaml`, `fusion.yaml`, `config/`에 남긴다. 모든 방법의 출력 공백을 지표의 평가율에 포함하며, 공통 평가 구간의 비교도 `report/metrics.json`에 별도로 보관한다.

최종 rosbag과 사람이 볼 결과: `/home/user/samba/shared/local/GNSS_VIO_융합/GPS_소실_구간/`. bag은 중복 없이 이동했고 소형 결과는 양쪽 보존했다.
