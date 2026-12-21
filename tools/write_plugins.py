content = '''<?xml version="1.0"?>
<robot xmlns:xacro="http://ros.org/wiki/xacro">
  <ros2_control name="GazeboSystem" type="system">
    <hardware>
      <plugin>gz_ros2_control/GazeboSimSystem</plugin>
    </hardware>
    <joint name="joint_1">
      <command_interface name="position"><param name="min">-2.967</param><param name="max">2.967</param></command_interface>
      <state_interface name="position"/><state_interface name="velocity"/>
    </joint>
    <joint name="joint_2">
      <command_interface name="position"><param name="min">-1.745</param><param name="max">2.269</param></command_interface>
      <state_interface name="position"/><state_interface name="velocity"/>
    </joint>
    <joint name="joint_3">
      <command_interface name="position"><param name="min">-3.491</param><param name="max">1.222</param></command_interface>
      <state_interface name="position"/><state_interface name="velocity"/>
    </joint>
    <joint name="joint_4">
      <command_interface name="position"><param name="min">-4.712</param><param name="max">4.712</param></command_interface>
      <state_interface name="position"/><state_interface name="velocity"/>
    </joint>
    <joint name="joint_5">
      <command_interface name="position"><param name="min">-2.269</param><param name="max">2.269</param></command_interface>
      <state_interface name="position"/><state_interface name="velocity"/>
    </joint>
    <joint name="joint_6">
      <command_interface name="position"><param name="min">-6.283</param><param name="max">6.283</param></command_interface>
      <state_interface name="position"/><state_interface name="velocity"/>
    </joint>
  </ros2_control>
</robot>
'''
with open('/home/lian/abbsort_ws/src/abbsort_description/urdf/abbsort_plugins.xacro', 'w') as f:
    f.write(content)
print('written')
