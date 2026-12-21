import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder

def generate_launch_description():
    gz_share = get_package_share_directory("abbsort_gazebo")
    ctrl_share = get_package_share_directory("abbsort_control")
    task_share = get_package_share_directory("abbsort_task")
    moveit_share = get_package_share_directory("abb_irb1200_7_70_moveit_config")
    desc_share = get_package_share_directory("abbsort_description")
    moveit_config = (
        MoveItConfigsBuilder("abb_irb1200_7_70", package_name="abb_irb1200_7_70_moveit_config")
        .robot_description(file_path=os.path.join(desc_share, "urdf", "abbsort.urdf.xacro"))
        .robot_description_semantic(file_path=os.path.join(moveit_share, "config", "abb_irb1200_7_70.srdf.xacro"))
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .joint_limits(file_path="config/joint_limits.yaml")
        .planning_pipelines(pipelines=["pilz_industrial_motion_planner"])
        .to_moveit_configs()
    )
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gz_share, "launch", "abbsort_perpendicular.launch.py")))
    controllers = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ctrl_share, "launch", "controllers.launch.py")),
        launch_arguments={"use_sim": "true"}.items())
    detector = Node(package="abbsort_perception", executable="region_detector", output="screen",
                    parameters=[{"plane_z": 0.18, "base_frame": "base_link"}])
    conveyor = Node(package="abbsort_task", executable="conveyor_control", output="screen",
                    parameters=[{"entity_name": "parcel_sd", "speed": 0.10, "stop_x": 0.0,
                                 "conveyor_y": 0.48, "conveyor_z": 0.63}])
    weight = Node(package="abbsort_task", executable="weight_node", output="screen",
                  parameters=[{"parcel_frame": "parcel_sd", "region_id": "山东",
                               "mass_kg": 0.15, "platform_x": -0.20, "platform_y": 0.84}])
    fsm = Node(package="abbsort_task", executable="sorting_fsm", output="screen",
               parameters=[os.path.join(task_share, "config", "sorting_layout.yaml"), moveit_config.to_dict()])
    return LaunchDescription([
        gazebo,
        controllers,
        TimerAction(period=5.0, actions=[detector, conveyor, weight, fsm]),
    ])
