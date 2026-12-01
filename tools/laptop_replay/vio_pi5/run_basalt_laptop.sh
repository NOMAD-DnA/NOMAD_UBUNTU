#!/bin/bash
# 노트북 재생용: Pi5 run_basalt_cpp.sh와 같은 구조(프론트·백엔드 한 그룹), 시뮬 시간, 보정 파일은 환경변수 NOMAD_VIO_CAL.
set -eo pipefail
bin=/home/user/nomad_laptop_test_ws/forks/vio_pi5_ws/install/basalt_ros/lib/basalt_ros
cfg=/home/user/nomad_laptop_test_ws/configs/basalt_vio_config.json
front=; back=
cleanup() { trap - EXIT INT TERM; [ -n "$front" ] && kill -INT "$front" 2>/dev/null || true; [ -n "$back" ] && kill -INT "$back" 2>/dev/null || true; wait || true; }
trap cleanup EXIT INT TERM
common=(--ros-args -r __ns:=/basalt -p "calibration_file:=${NOMAD_VIO_CAL:?}" -p "vio_config_file:=$cfg" -p use_sim_time:=true)
"$bin/vio_frontend_node" "${common[@]}" -r __node:=vio_frontend -r left_image:=/oak/left/image_rect -r right_image:=/oak/right/image_rect &
front=$!
"$bin/vio_backend_node" "${common[@]}" -r __node:=vio_backend -r imu:=/oak/imu/data &
back=$!
set +e
wait -n "$front" "$back"
exit $?
