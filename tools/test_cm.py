import subprocess

script = '''#!/bin/bash
source /opt/ros/humble/setup.bash
source /home/lian/abbsort_ws/install/setup.bash
xacro /home/lian/abbsort_ws/src/abbsort_description/urdf/abbsort.urdf.xacro > /tmp/robot.urdf 2>/dev/null
python3 - << 'PYEOF'
import subprocess, yaml
urdf = open('/tmp/robot.urdf').read()
params = {'ros2_control_node': {'ros__parameters': {'robot_description': urdf}}}
with open('/tmp/cm_params.yaml', 'w') as f:
    yaml.safe_dump(params, f)
PYEOF
timeout 15 /opt/ros/humble/lib/controller_manager/ros2_control_node --ros-args --params-file /home/lian/abbsort_ws/install/abbsort_control/share/abbsort_control/config/abbsort_controllers.yaml --params-file /tmp/cm_params.yaml 2>&1 | grep -aE 'Loading hardware|Register|Exception|Could not|error' | head -10
'''
with open('/tmp/test_cm.sh', 'w') as f:
    f.write(script)
subprocess.run(['bash', '/tmp/test_cm.sh'])
