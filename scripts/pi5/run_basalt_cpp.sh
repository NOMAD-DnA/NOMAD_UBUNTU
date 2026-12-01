#!/bin/bash
set -eo pipefail
config=/home/user/nomad_ws/config
bin=/home/user/nomad_ws/install/basalt_ros/lib/basalt_ros
front=
back=
cleanup() {
  trap - EXIT INT TERM
  if [ -n "$front" ]; then kill -INT "$front" 2>/dev/null || true; fi
  if [ -n "$back" ]; then kill -INT "$back" 2>/dev/null || true; fi
  wait || true
}
trap cleanup EXIT INT TERM
common=(--ros-args -r __ns:=/basalt -p "calibration_file:=$config/oak_basalt_calib.json" -p "vio_config_file:=${NOMAD_BASALT_VIO_CONFIG:-$config/basalt_vio_config.json}" -p use_sim_time:=false)
"$bin/vio_frontend_node" "${common[@]}" -r __node:=vio_frontend -r left_image:=/oak/left/image_rect -r right_image:=/oak/right/image_rect &
front=$!
"$bin/vio_backend_node" "${common[@]}" -r __node:=vio_backend -r imu:=/oak/imu/data &
back=$!
set +e
wait -n "$front" "$back"
status=$?
exit "$status"
