#!/usr/bin/env bash
# Pi5에서 실행: window_xy 시험 융합기를 기존 ~/nomad_ws와 분리된 ~/nomad_fusion_test_ws에 빌드한다.
# 기존 설치본·설정은 건드리지 않는다. 사용: bash build_on_pi5.sh <키트 폴더>
set -euo pipefail
kit=$(cd "${1:?키트 폴더}" && pwd)
base_sha=5dcc17911cad9a8b9fb88e1bf47d4756d49c31fb27c7a8ade0450b9ee23fcb56   # 11-13 Pi5 설치본 fusion_node.cpp (이 시험판의 출발점)
board=$(sha256sum ~/nomad_ws/src/nomad_localization/src/fusion_node.cpp | cut -d' ' -f1)
if [ "$board" != "$base_sha" ]; then echo "중단: 보드 fusion_node.cpp가 시험판의 출발점과 다릅니다($board). 최신 보드 코드에 다시 맞춰야 합니다."; exit 3; fi
ws=~/nomad_fusion_test_ws
mkdir -p $ws/src; rm -rf $ws/src/nomad_localization; cp -a "$kit/nomad_localization" $ws/src/
cache=~/nomad_ws/build/nomad_localization/CMakeCache.txt
py=$(grep -m1 '^Python3_EXECUTABLE' $cache | cut -d= -f2-); np=$(grep -m1 '^Python3_NumPy_INCLUDE_DIRS' $cache | cut -d= -f2- || true)
set +u; source /home/user/nomad_ros.sh; source ~/nomad_ws/install/setup.bash; set -u
cd $ws
args=(-DCMAKE_BUILD_TYPE=Release "-DCMAKE_CXX_FLAGS=-include cstdint -Wno-error" -DBUILD_TESTING=OFF)
[ -n "$py" ] && args+=("-DPython3_EXECUTABLE=$py"); [ -n "$np" ] && args+=("-DPython3_NumPy_INCLUDE_DIRS=$np")
colcon build --base-paths src --packages-select nomad_localization --cmake-args "${args[@]}" 2>&1 | tee build.log
strings install/nomad_localization/lib/nomad_localization/fusion_node | grep -q window_xy && echo "빌드 완료: window_xy 포함"
