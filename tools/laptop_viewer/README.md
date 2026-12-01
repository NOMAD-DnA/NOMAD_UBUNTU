# laptop_viewer — 노트북 궤적 보기 (Python, 시각화용)

**노트북 전용.** 가벼운 궤적을 받아 그리거나, 재생 결과로 그림·영상·html을 만든다. 보드 코드가 아니다(사용자 규칙상 시각화용 Python 허용).

| 파일 | 내용 |
|---|---|
| `live_fusion_view.py`, `live_fusion_view_mag.py` | 재생 중 융합·VIO·GNSS 궤적 실시간 보기 |
| `fusion_playback_view.py`, `windowxy_field_view.py` | 저장된 결과 다시 보기 |
| `make_localization_video.py`, `compose_vio_video.py` | 결과 영상 만들기 |
| `make_replay_html.py` + `replay_view_template.html` | 재생 결과 html |
| `make_gate_slider_html.py`, `make_gate_tuner_html.py` + `gate_slider_template.html` | GNSS 게이트 값 비교 html |
| `plot_replay_png.py`, `plot_matrix_vio.py` | 그림 |
| `tester/` | VIO 시험기 초기판(`vio_fusion_tester.py`, `relay_feed_test.py`, `pi5_fusion_{on,off,status}.sh`). 현재 쓰는 판은 공유 GUI의 `vio_tester.py`(feat/gui 대상) |

- 출처: `forks/gnss_windowxy_ws/tools/`, `forks/vio_pi5_ws/tools/`, `nomad_laptop_test_ws/tools/plot_matrix_vio.py`.
- html 템플릿은 plotly를 cdnjs에서 불러온다. 비밀번호 칸(`tester/vio_fusion_tester.py`)은 입력만 받고 저장하지 않는다.
