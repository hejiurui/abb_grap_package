import subprocess

rtti_script = '''#!/bin/bash
source /opt/ros/humble/setup.bash
source /home/lian/abbsort_ws/install/setup.bash
timeout 12 /opt/ros/humble/lib/controller_manager/ros2_control_node --ros-args --params-file /tmp/cm_params.yaml --params-file /home/lian/abbsort_ws/install/abbsort_control/share/abbsort_control/config/abbsort_controllers.yaml > /tmp/rtti.log 2>&1
grep -aE "Loading hardware|Loaded hardware|Exception|FAILED|Success|SystemInterface|typeinfo" /tmp/rtti.log | head -12
'''
with open('/tmp/rtti_check.sh', 'w') as f:
    f.write(rtti_script)
subprocess.run(['bash', '/tmp/rtti_check.sh'])
