from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, Command, FindExecutable
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    desc_share = get_package_share_directory("abbsort_description")
    ctrl_share = get_package_share_directory("abbsort_control")
    use_sim = LaunchConfiguration("use_sim")
    robot_desc = Command([
        FindExecutable(name="xacro"),
        " ",
        os.path.join(desc_share, "urdf", "abbsort.urdf.xacro"),
        " use_fake_hardware:=false use_gz:=true",
    ])
    jtb = Node(package="controller_manager", executable="spawner",
               arguments=["arm_controller", "--controller-manager", "/controller_manager"], output="screen")
    jsb = Node(package="controller_manager", executable="spawner",
               arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"], output="screen")
    grip = Node(package="controller_manager", executable="spawner",
                arguments=["gripper_controller", "--controller-manager", "/controller_manager"], output="screen")
    return LaunchDescription([jtb, jsb, grip])
