#!/usr/bin/env bash
set -eo pipefail

source /home/lian/abbsort_ws/setup_abbsort_env.sh
export DISPLAY="${DISPLAY:-:0}"

if [[ "${1:-}" == "--gui" ]]; then
  export ABBSORT_GUI=1
  export LIBGL_ALWAYS_SOFTWARE=1
fi

rm -f /dev/shm/fastrtps_* 2>/dev/null || true
ros2 daemon stop >/dev/null 2>&1 || true

ros2 launch abbsort_gazebo abbsort_perpendicular.launch.py &
GZ_PID=$!
sleep 8
ros2 launch abbsort_control controllers.launch.py &
CTRL_PID=$!
sleep 6
ros2 launch abbsort_control moveit.launch.py &
MOVEIT_PID=$!

trap 'kill $GZ_PID $CTRL_PID $MOVEIT_PID 2>/dev/null' EXIT
wait
