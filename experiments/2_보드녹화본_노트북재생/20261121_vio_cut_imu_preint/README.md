# VIO 끊김 주입(vio13 200~230 s) — 브리지 vs 스위치 vs OAK IMU 사전적분

| 항목 | 내용 |
|---|---|
| 분류 | `2_보드녹화본_노트북재생` (보드 녹화본 → 노트북 재생) |
| 날짜 | 2026-11-21 (KST) |
| 언급한 기록 | GPT/Codex · Claude · 컴퓨터 파일 |
| 표시 | 기록 불일치(복귀 후 오차 수치) → 해결 |

## 목적
VIO가 끊겼을 때 IMU·GNSS로 이어 붙이는 방법 고르기.

## 어디서 · 어떤 데이터
노트북. vio13 재생 입력에서 `/basalt/odom` 30 s를 지운 모의 시험.

## 코드 판
`forks/gnss_windowxy_ws` build33~40(.windowxy_v27_switchs, v28_oakgyro, v29_preint1 등), `bridge_gyro_topic`, `windowxy_fail_preint`

## 방법
### 실제 실행 이력(기록 기준)
ZED 자이로 브리지·스위치(s)·OAK 자이로 브리지·사전적분(PreintCost) + 출력 분산·거르기·바이어스·σ 격자·데드밴드·CV 등 18판 비교.

### 재현용 명령(이번에 실행하지 않음, 참고용)
```
bash tools/laptop_replay/vio_pi5/run_fusion_only_replay.sh <vio13> <VIOCUT 입력> windowxy_fail_preint:=true ...
```

## 결과 수치
- ZED 브리지: 끊김 중 중앙/최대 0.96 / 1.42 m, 복귀 뒤 중앙 41.7 m · 최대(끝) 103.7 m 발산
- 원인 실측: ZED 자이로 yaw 적분이 VIO의 1.65~1.8배(축 불일치), OAK 자이로는 거의 1:1(잔차 0.005 rad/s)
- OAK 자이로 브리지: 끝 0.26 m
- OAK 사전적분 18판: 끊김 중앙 0.86~1.24 m, 끝 0.04~0.26 m
- 출력 분산 1 s(I판) 점프 32→10번
- 데드밴드 1.0·2.0 m는 발산, 바이어스 풀이·σ 조절·GNSS 약화는 효과 없음

## 결론 · 한계
끊김은 재생 입력에서 지운 모의. 선택은 사용자에게 맡김. Pi5 보드 반영 없음.

## 원자료 위치(업로드 안 함)
공유 `NOMAD_센서녹화/20261120/131757_vio13/fusion_replay_20261121_VIOCUT_200_230*`

## 이 폴더의 파일
작은 결과 파일만 복사했다(각 1 MB 미만). 원본은 그대로 두었다.

| 파일 | 원본 경로 | 비고 |
|---|---|---|
| `vio13_VIO끊김_200_230_브리지vs스위치.json` | `/home/user/samba/shared/NOMAD_센서녹화/20261120/131757_vio13/rosbag/20261120_131750_vio13/analysis_20261120/vio13_VIO끊김_200_230_브리지vs스위치.json` |  |
| `vio13_VIO끊김_200_230_ZEDvsOAK자이로.json` | `/home/user/samba/shared/NOMAD_센서녹화/20261120/131757_vio13/rosbag/20261120_131750_vio13/analysis_20261120/vio13_VIO끊김_200_230_ZEDvsOAK자이로.json` |  |
| `vio13_VIO끊김_200_230_ZEDvsOAK자이로.png` | `/home/user/samba/shared/NOMAD_센서녹화/20261120/131757_vio13/rosbag/20261120_131750_vio13/analysis_20261120/vio13_VIO끊김_200_230_ZEDvsOAK자이로.png` |  |
| `vio13_VIO끊김_200_230_사전적분_수정후.json` | `/home/user/samba/shared/NOMAD_센서녹화/20261120/131757_vio13/rosbag/20261120_131750_vio13/analysis_20261120/vio13_VIO끊김_200_230_사전적분_수정후.json` |  |
| `vio13_VIO끊김_200_230_사전적분.png` | `/home/user/samba/shared/NOMAD_센서녹화/20261120/131757_vio13/rosbag/20261120_131750_vio13/analysis_20261120/vio13_VIO끊김_200_230_사전적분.png` |  |
| `vio13_VIO끊김_18판전체.json` | `/home/user/samba/shared/NOMAD_센서녹화/20261120/131757_vio13/rosbag/20261120_131750_vio13/analysis_20261120/vio13_VIO끊김_18판전체.json` |  |
| `vio13_VIO끊김_후보전체.json` | `/home/user/samba/shared/NOMAD_센서녹화/20261120/131757_vio13/rosbag/20261120_131750_vio13/analysis_20261120/vio13_VIO끊김_후보전체.json` |  |
| `vio13_VIO끊김_시그마비교.png` | `/home/user/samba/shared/NOMAD_센서녹화/20261120/131757_vio13/rosbag/20261120_131750_vio13/analysis_20261120/vio13_VIO끊김_시그마비교.png` |  |
| `VIOCUT_200_230_README.txt` | `/home/user/samba/shared/NOMAD_센서녹화/20261120/131757_vio13/rosbag/20261120_131750_vio13/fusion_replay_20261121_VIOCUT_200_230/README.txt` |  |

## 근거 기록
- log/NOMAD_모듈통합_리팩토링/로그기록.md 5181~5299행
- Claude 세션 d8470359 요약(11-21)

경로는 작성자 노트북 기준이다(`log/…`, `관련자료/…`는 프로젝트 폴더 안). 이 저장소에는 없다.
