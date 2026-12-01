#!/bin/bash
# Runs supervisor_scenario against a fake Basalt group in a temporary directory.
# Uses only localhost and the given ROS_DOMAIN_ID. Never touches the real trial.
set -u
bin=$(cd "$(dirname "$0")" && pwd)
tmp=$(mktemp -d)
run="$tmp/run"; mkdir -p "$run/ros"
export NOMAD_TEST_RUN="$run" NOMAD_TEST_STARTS="$run/starts"
export ROS_LOCALHOST_ONLY=1 ROS_LOG_DIR="$run/ros"
: "${ROS_DOMAIN_ID:?set an isolated ROS_DOMAIN_ID}"
printf '%s\n' "$run" > "$tmp/pointer"
fake="$tmp/fake_basalt.sh"; cp "$bin/fake_basalt.sh" "$fake"; chmod +x "$fake"
setsid bash "$fake" </dev/null >"$run/vio.log" 2>&1 &
echo $! > "$run/vio.pid"
sleep 0.5
"$bin/vio_supervisor" --ros-args -p run_dir:="$run" -p pointer_file:="$tmp/pointer" -p lock_dir:="$tmp" \
  -p basalt_script:="$fake" -p vio_profile:=/dev/null -p failed_hold_s:=1.0 -p startup_grace_s:=3.0 \
  -p cooldown_s:=3.0 -p max_restarts:=2 -p stationary_hold_s:=0.5 -p stationary_timeout_s:=3.0 \
  -p stop_step_s:=1.0 >"$tmp/supervisor.log" 2>&1 &
sup=$!
"$bin/supervisor_scenario"
code=$?
kill -INT $sup 2>/dev/null; wait $sup 2>/dev/null
pid=$(cat "$run/vio.pid"); kill -KILL -- -"$pid" 2>/dev/null
echo "--- supervisor log"; grep -E "VIO_SUPERVISOR|ERROR" "$tmp/supervisor.log"
echo "--- vio.log files: $(ls "$run" | grep -c '^vio.*\.log$')"
rm -rf "$tmp"
exit $code
