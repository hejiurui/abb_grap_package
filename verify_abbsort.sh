#!/usr/bin/env bash
set -eo pipefail

source /home/lian/abbsort_ws/setup_abbsort_env.sh
ros2 daemon stop >/dev/null 2>&1 || true
sleep 1

echo "== ROS 节点 =="
timeout 10 ros2 node list

echo "== 控制器状态 =="
timeout 10 ros2 control list_controllers

echo "== 当前关节状态 =="
timeout 10 ros2 topic echo /joint_states --once

echo "== 发送 PTP 测试轨迹 =="
timeout 25 ros2 action send_goal /arm_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory \
  "{trajectory: {joint_names: [joint_1, joint_2, joint_3, joint_4, joint_5, joint_6], points: [{positions: [0.0, -0.3, 0.3, 0.0, 0.3, 0.0], time_from_start: {sec: 3}}]}}"

echo "== 到位后的关节状态 =="
timeout 10 ros2 topic echo /joint_states --once
