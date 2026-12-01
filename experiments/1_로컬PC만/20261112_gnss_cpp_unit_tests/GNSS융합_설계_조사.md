# GNSS 융합 재설계 — 사전 조사 (2026-11-12, 읽기만)

사용자 방향: VIO 주도, GNSS는 오래 쌓인 xy 오차만 천천히 보정, z는 GNSS로 고치지 않음, 적응형 시그마는 수신기 정보를 최대한 써서 보수적으로. 아직 설계 논의 단계이며 코드·보드 변경 없음.

## 1. 수신기와 GNSS 노드 (확인)
- 수신기: u-blox **ZED-F9P**, HPG 1.51, 프로토콜 27.50, GPS/GLO/GAL/BDS/SBAS/QZSS (log/GPS_융합 MON-VER 기록). Pi5 USB `1546:01a9`, `/dev/ttyACM0`.
- 노드 `nomad_gnss/node.py`(Python): 설정 쓰기 없이 **UBX NAV-PVT만 1Hz poll**. 내보내는 값: 위경도·고도, hAcc/vAcc(→공분산), fix 종류(single/DGNSS/float/fixed), 위성 수, PDOP. 보정 나이는 NaN.
- NAV-PVT에 있지만 버리는 값: 속도 velN/E/D·sAcc, headMot·headAcc, flags.
- 아예 안 받는 것: 위성별 C/N0·고도각·사용 여부(NAV-SAT), HDOP(NAV-DOP), 신호별 품질(NAV-SIG), 재밍/RF(MON-RF), 보정 나이(NAV-PVT/NAV-SAT로 가능). 모두 poll만으로 받을 수 있음(수신기 설정 변경 불필요) — 실제 응답은 미확인.
- 시각 검사: epoch가 Pi5 시계보다 조금이라도 미래이거나 2초 넘게 과거면 버림.

## 2. 지금 융합 구조 (fusion_node.cpp, 확인)
- 10초 창(키프레임 5Hz) Ceres. VIO 상대 잔차 σ 0.08 m/√s·0.02 rad/√s, GNSS 3축 잔차(σ=max(설정 0.5/1.0, 수신기 hAcc/vAcc), RTK fixed 아니면 ≥1.5), Huber 3.
- 1Hz fix가 그 시각의 모든 키프레임(5Hz)에 붙음(gps_at).
- 창 맨 앞 키프레임에 이전 해 기준 prior(0.2 m, 0.05 rad)만 두고, 매 풀이(10 Hz) 결과로 map 보정(6자유도 전체)을 바로 바꿈. 보정 속도 제한 없음.
- z도 GNSS 잔차에 들어가고, 보정은 6자유도 → GNSS 고도가 공용 위치 z에 들어감.
- alignment_require_rtk_fixed=false → 단독 측위로도 yaw 정렬.

## 3. 실측 근거
- 15:04 녹화(`주행기록/20261111_150453_735854.nomad`, 185초, 차 정지): GNSS single, 위성 10~11, PDOP 2.4~2.8, 수신기 hAcc 7.1~7.7 m. GNSS 범위 E 4.0 m·N 10.1 m·U 16.1 m, 1초 간격 이동 중앙 0.13 m(천천히 흘러가는 상관 오차).
  - VIO: x 0.12·y 0.27·z 0.04 m.
  - **공용 위치: x 6.1·y 10.4·z 14.9 m** → σ가 7 m여도 공용 위치가 GNSS를 거의 그대로 따라감, z도 따라감.
  - 해석(추정): 창이 미끄러질 때 prior를 직전 해에 다시 묶어서 GNSS 정보가 매 풀이마다 누적되고, GNSS 오차는 시간 상관이라 σ를 키워도 결국 끌려감. 시그마 값만이 아니라 구조 문제.
- 10-29 정지 측정(log/GNSS_Pi5_인계): 창가 RTK FLOAT 수평 1σ 0.38 m, 창 안쪽 DGNSS 9.23 m. 두 곳 **위성 수 12 동일, HDOP 1.79/2.11로 비슷, C/N0 중앙 31.75 vs 13.0 dB-Hz** → 위성 수·DOP보다 C/N0가 품질을 훨씬 잘 가름.
- Pi5 시험 폴더 gnss.log: 11-12 10:35~11:38 시험 4개는 **모든 epoch를 "stale/future"로 버림**(GNSS 미사용). 원인은 현장에서 Pi5 시계와 GNSS UTC 차이로 추정(차이 값은 로그에 없음). 실내 시험은 "UTC not resolved"(fix 없음).
- GUI 녹화 25+9개 중 유효 GNSS가 있는 것은 15:04 하나뿐. "밖에서 발산한" 시험 기록은 이 노트북·공유 녹화에서 찾지 못함.

## 4. 재현
- `python3 -I gnss_scan.py <녹화 폴더>...` (이 폴더) — 녹화별 유효 fix 수, fix 종류, 위성 수, PDOP, hAcc, 산포, 융합 모드.
