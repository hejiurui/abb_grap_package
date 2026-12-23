import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable, DeclareLaunchArgument, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_prefix, get_package_share_directory

def generate_launch_description():
    abbsort_gazebo = get_package_share_directory("abbsort_gazebo")
    abbsort_description = get_package_share_directory("abbsort_description")
    world_path = os.path.join(abbsort_gazebo, "worlds", "abbsort_perpendicular.world")
    model_path = os.path.join(abbsort_gazebo, "models")
    abb_share = get_package_share_directory("abb_irb1200_support")
    plugin_path = os.path.join(get_package_prefix("abbsort_gazebo"), "lib")
    gazebo_resource = SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", model_path + os.pathsep + abb_share + "/..")
    system_plugin_path = SetEnvironmentVariable("GZ_SIM_SYSTEM_PLUGIN_PATH", plugin_path)
    legacy_plugin_path = SetEnvironmentVariable("IGN_GAZEBO_SYSTEM_PLUGIN_PATH", plugin_path)
    display = SetEnvironmentVariable("DISPLAY", os.environ.get("DISPLAY") or ":0")
    robot_description = {"robot_description": __import__("xacro").process_file(os.path.join(abbsort_description, "urdf", "abbsort.urdf.xacro")).toxml(), "use_sim_time": True}
    rsp = Node(package="robot_state_publisher", executable="robot_state_publisher", parameters=[robot_description], output="screen")
    gui_mode = os.environ.get("ABBSORT_GUI", "0") == "1"
    gz_args = f"{world_path} -v 4 -r" if gui_mode else f"{world_path} -v 4 -r -s"
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")),
        launch_arguments={"gz_args": gz_args}.items()
    )
    spawn = Node(package="ros_gz_sim", executable="create", arguments=["-topic", "robot_description", "-name", "abb_irb1200", "-x", "0.45", "-y", "0.33", "-z", "0.45"], output="screen")
    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            "/world/abbsort_world/pose/info@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V",
            "/camera/image_raw@sensor_msgs/msg/Image[ignition.msgs.Image",
            "/camera/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo",
        ],
        output="screen",
    )
    camera_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        arguments=[
            "--x", "-0.45", "--y", "0.15", "--z", "0.85",
            "--qx", "0.7071068", "--qy", "-0.7071068", "--qz", "0", "--qw", "0",
            "--frame-id", "base_link", "--child-frame-id", "camera_link_optical",
        ],
        output="screen",
    )
    spawn_delayed = TimerAction(period=4.0, actions=[spawn])
    return LaunchDescription([display, gazebo_resource, system_plugin_path, legacy_plugin_path, rsp, gazebo, spawn_delayed, bridge, camera_tf])
