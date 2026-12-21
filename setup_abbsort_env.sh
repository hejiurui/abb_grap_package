#!/usr/bin/env bash
source /opt/ros/humble/setup.bash
source /home/lian/abbsort_ws/install/setup.bash

export AMENT_PREFIX_PATH=/home/lian/gz_fix/opt/ros/humble:${AMENT_PREFIX_PATH}
export LD_LIBRARY_PATH=/opt/ros/humble/lib:/home/lian/gz_fix/opt/ros/humble/lib:${LD_LIBRARY_PATH:-}
export FASTRTPS_DEFAULT_PROFILES_FILE=/home/lian/fastdds_udp.xml
