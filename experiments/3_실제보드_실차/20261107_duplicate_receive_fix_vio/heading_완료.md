# 메인 궤적 방위 표시 — 2026-11-07 17:44:03 KST

- 메인 3D 궤적 오른쪽 위104×122px Qt방위계 추가. 기존 PUBLIC 우선, FUSION/VIO 순으로 최신 자세와 기존 전방축 설정을 사용. 수신중인 값만 사용하며 센서·DDS·SSH·보드코드/설정 변경 없음.
- 신선한 융합 진단의 global_heading_valid가 true이며자세유효조건을만족하면 N/E/S/W·북쪽0°시계방향 방위각. 미확정/원본VIO이면 +Y/+X/-Y/-X·로컬+X반시계각도 및 방위미확정. 오래된/무효/전방수직 값은 화살표 숨김. 관전의기존캐시age반영. 3D 시점회전과별개인XY방향HUD.
- 기존 카메라전방 표시설정은 IMU=base 시험값이며 실제차체캘리로승격하지않음. 지자계 채택조건/캘리 설정은변경하지않음.
- 새파일heading_indicator.py, 변경monitor.py/README.md. 소스 관련자료/통합_실시간시험_20261106/laptop_monitor 및 handoff앱, 기존공유앱/ZIP 갱신. 이전공유본과이전ZIP본문차이0확인후반영. 이전ZIP/소스 보존, 최종파일hash는distribution.json. Git푸시/보드재빌드/센서기동없음.
- /usr/bin/python3, QT_QPA_PLATFORM=offscreen로 test_heading_indicator9개+test_developer_windows4개+test_monitor_relay7개=20PASS. gui_tests.log. 신선한/오래된 진단, 문자열false, 좌표변환과관전·기존개발창회귀 포함.
- main_heading_preview.png는이전저장수신값으로UI배치를재생한화면이며실시간실험결과가아님. collector0/로컬미확정모드검사,별도창종료. 현재열린사용자GUI/보드는재시작하지않았으므로GUI다시열때적용.

## 초기 지자계 설명 보완

초기 방향을ZED지자계로맞추기로한설계는맞다. 직전실행기록에서 mag_calibration_confirmed=false, zed_to_reference_rotation_confirmed=false, global_heading_valid=false·heading_source=vio_seed로미보정지자계의채택이막혀있었다. Jetson종료후읽은저장GUI상태는오래된자료이므로재부팅후현재수신으로표현하지않는다. fusion_node의adopt_initial_heading은검증된최초MAG가있으면PUBLIC에도방위를반영하며,항상PUBLIC yaw를0으로고정하는것은아니다. 첫VIO이후MAG채택시현재위치를보존하며방향/이후이동축을수정한다. 이번에는설정수정/캘리를수행하지않았다.
