import subprocess

script = '''#!/bin/bash
source /opt/ros/humble/setup.bash
source /home/lian/abbsort_ws/install/setup.bash
python3 << 'PYEOF'
import os
p = os.environ.get("LD_LIBRARY_PATH", "NONE")
paths = p.split(':')
print(f"total {len(paths)} entries")
for x in paths:
    if 'gz_ros2' in x or 'ign_ros2' in x:
        print("FOUND:", x)
print("last 3:", paths[-3:])
PYEOF
'''
with open('/tmp/env_check.sh', 'w') as f:
    f.write(script)
subprocess.run(['bash', '/tmp/env_check.sh'])
