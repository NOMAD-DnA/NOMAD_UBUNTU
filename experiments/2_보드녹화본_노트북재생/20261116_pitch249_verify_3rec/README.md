# +2.49° 보정 VIO 재생 검증(녹화 3개)

| 항목 | 내용 |
|---|---|
| 분류 | `2_보드녹화본_노트북재생` (보드 녹화본 → 노트북 재생) |
| 날짜 | 2026-11-16 (KST) |
| 언급한 기록 | GPT/Codex · Claude · 컴퓨터 파일 |

## 목적
+2.49°가 다른 녹화에서도 z 하강을 없애는지.

## 어디서 · 어떤 데이터
노트북. gnss실험·실내_플래닝·수업공간 주행1 녹화.

## 코드 판
`vio_pitch_check_20261116/case_p249/calib/oak_basalt_calib.json`(sha 48564fc4 — 이 저장소 `config/pi5/oak_basalt_calib.json`)

## 방법
### 실제 실행 이력(기록 기준)
보정 없음 / +2.49°로 각각 재생, 6건 rc 0.

### 재현용 명령(이번에 실행하지 않음, 참고용)
```
python3 tools/make_case.py <세션> case_p249 2.49
bash tools/run_case.sh case_p249 bag 1.0 <도메인>
```

## 결과 수치
- z 기울기(없음→+2.49°): gnss실험 −2.76→+0.23, 실내_플래닝 −3.35→−0.05, 수업공간 −2.85→−0.57 cm/m
- 끝 z: −1.43→+0.27 / −1.11→0.00 / −0.36→−0.07 m
- 끊김·점프 0, 방향 변화 차 0.3° 이하
- 원점 복귀 오차는 개선 안 됨(3.10→3.59 m, 실행 간 0.5~0.8 m 흔들림 — yaw 드리프트 문제)

## 결론 · 한계
z 하강은 카메라–IMU 장착 pitch로 설명됨(추정 포함). 방향 드리프트는 별개 문제.

## 원자료 위치(업로드 안 함)
공유 `NOMAD_센서녹화/20261115/210543_gnss실험`(5.9 GB) 등

## 이 폴더의 파일
작은 결과 파일만 복사했다(각 1 MB 미만). 원본은 그대로 두었다.

| 파일 | 원본 경로 | 비고 |
|---|---|---|
| `summary.md` | `/home/user/samba/shared/NOMAD_센서녹화/20261115/210543_gnss실험/rosbag/20261115_210536_gnss실험/vio_pitch_check_20261116/summary.md` |  |
| `compare.md` | `/home/user/samba/shared/NOMAD_센서녹화/20261115/210543_gnss실험/rosbag/20261115_210536_gnss실험/vio_pitch_check_20261116/compare.md` |  |
| `compare.json` | `/home/user/samba/shared/NOMAD_센서녹화/20261115/210543_gnss실험/rosbag/20261115_210536_gnss실험/vio_pitch_check_20261116/compare.json` |  |
| `static.md` | `/home/user/samba/shared/NOMAD_센서녹화/20261115/210543_gnss실험/rosbag/20261115_210536_gnss실험/vio_pitch_check_20261116/static.md` |  |

## 근거 기록
- log/NOMAD_모듈통합_리팩토링/로그기록.md 4320~4327행
- Claude 세션 34fc63cf(11-16)

경로는 작성자 노트북 기준이다(`log/…`, `관련자료/…`는 프로젝트 폴더 안). 이 저장소에는 없다.
