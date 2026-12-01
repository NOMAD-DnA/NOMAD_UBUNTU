# GUI 수신량 비교 실험

- [2026-11-07 실측 결과·그래프·표](results/20261107_163734/시험결과.md)
- 실험 전용 C++ 도구: `../통합_실시간시험_20261106/monitor_loadtest_20261107/`
- Jetson 파일 측정기: `../관측부하_20261107/sample_jetson.sh`
- 기존 센서·VIO·융합·지도/GUI 제품 소스는 이번 비교에서 수정하지 않음.

저장된 결과 재분석(센서 기동 없음):

```bash
cd "/home/user/Documents/ChatGPT/lig 프로젝트/관련자료/GUI_수신부하_실험_20261107"
python3 analyze_pi.py results/20261107_163734
python3 analyze_jetson.py --timeline results/20261107_163734/timeline.json --sampler-dir results/20261107_163734/jetson_sampler --output-dir results/20261107_163734/jetson_analysis
python3 analyze_basalt_log.py results/20261107_163734/timeline.json results/20261107_163734/vio.log
```

`run_matrix.py`는 이미 켜진 모듈에서 실제 수신 부하를 만드는 시험용이다. 단순 결과 보기에 실행하지 않는다. 상세 실행 이력은 `log/NOMAD_모듈통합_리팩토링/로그기록.md`·`빌드.md`에 보관한다.
