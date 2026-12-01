# 'gnss실험' 녹화 VIO + drift_correction 융합 재생, 원점 복귀 오차 판독

| 항목 | 내용 |
|---|---|
| 분류 | `2_보드녹화본_노트북재생` (보드 녹화본 → 노트북 재생) |
| 날짜 | 2026-11-16 (녹화 11-15 21:05) (KST) |
| 언급한 기록 | GPT/Codex · Claude · 컴퓨터 파일 |
| 표시 | 기록 불일치(방향 드리프트 수치) → 둘 다 기록 |

## 목적
실제 녹화에서 새 보정 방식(drift_correction)이 어떻게 동작하는지.

## 어디서 · 어떤 데이터
노트북. 11-15 21:05 실내/근처 GNSS 녹화(222 s).

## 코드 판
`~/nomad_laptop_test_ws/forks/gnss_drift_ws`(수정본_GNSS_20261112 사본), `run_fusion_replay.sh`·`run_fusion_replay_cal.sh`(이 저장소 `tools/laptop_replay/gnss_windowxy/`), 뷰어 `fusion_playback_view.py`.

## 방법
### 실제 실행 이력(기록 기준)
bag 재생 → Basalt → fusion_node(drift_correction) 기록 후 재생 보기.

### 재현용 명령(이번에 실행하지 않음, 참고용)
```
bash tools/laptop_replay/gnss_windowxy/run_fusion_replay_cal.sh <gnss실험 폴더> <calib json> 1.0   # 노트북 전용
python3 tools/laptop_viewer/fusion_playback_view.py <result_bag>
```

## 결과 수치
- GPS 222개 중 유효 107(단독, σ 중앙 10.7 m), 재획득 때 45~67 m 튐 → 융합이 거부(정상)
- 공칭 보정 VIO 끝 (3.89, 0.13) m: 실제는 출발점 5~10 cm 안 복귀(사용자 확인) → 갈/올 방향 차로 본 yaw 드리프트 약 8.7°
- +2.49° 재생(02:15): 끝 VIO 방향 +5.7°, 지자계 기준 VIO 방향 드리프트 약 5.6°
- 영상용 재실행(02:47): 끝 수평 오차 VIO 2.85 m / 융합 2.69 m

## 결론 · 한계
원점 복귀 오차의 대부분은 yaw 드리프트. 02:10 재생(fusion_replay_20261116_021045)은 남은 노드 때문에 **무효**(INVALID.txt).

## 원자료 위치(업로드 안 함)
공유 `NOMAD_센서녹화/20261115/210543_gnss실험`(5.9 GB), 결과 bag·mp4 업로드 안 함

## 이 폴더의 파일
작은 결과 파일만 복사했다(각 1 MB 미만). 원본은 그대로 두었다.

| 파일 | 원본 경로 | 비고 |
|---|---|---|
| `video_README.md` | `/home/user/samba/shared/NOMAD_센서녹화/20261115/210543_gnss실험/rosbag/20261115_210536_gnss실험/fusion_replay_20261116_024717/video/README.md` |  |
| `021045_INVALID.txt` | `/home/user/samba/shared/NOMAD_센서녹화/20261115/210543_gnss실험/rosbag/20261115_210536_gnss실험/fusion_replay_20261116_021045/INVALID.txt` |  |

## 근거 기록
- log/NOMAD_모듈통합_리팩토링/로그기록.md 4295~4308, 4334~4354행
- Claude 세션 19170f82 요약(11-15)

경로는 작성자 노트북 기준이다(`log/…`, `관련자료/…`는 프로젝트 폴더 안). 이 저장소에는 없다.
