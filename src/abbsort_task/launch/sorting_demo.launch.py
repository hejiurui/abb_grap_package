import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    task_share = get_package_share_directory("abbsort_task")
    perception_share = get_package_share_directory("abbsort_perception")
    desc_share = get_package_share_directory("abbsort_description")
    moveit_share = get_package_share_directory("abb_irb1200_7_70_moveit_config")
    moveit_config = (
        MoveItConfigsBuilder(
            "abb_irb1200_7_70", package_name="abb_irb1200_7_70_moveit_config"
        )
        .robot_description(file_path=os.path.join(desc_share, "urdf", "abbsort.urdf.xacro"))
        .robot_description_semantic(
            file_path=os.path.join(moveit_share, "config", "abb_irb1200_7_70.srdf.xacro")
        )
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .joint_limits(file_path="config/joint_limits.yaml")
        .planning_pipelines(pipelines=["pilz_industrial_motion_planner"])
        .to_moveit_configs()
    )

    weight_nodes = [
        Node(
            package="abbsort_task",
            executable="weight_node",
            name=f"weight_{name}",
            output="screen",
            parameters=[os.path.join(task_share, "config", "weight_nodes.yaml")],
        )
        for name in (
            "sd_light", "sd_heavy",
            "hb_light", "hb_heavy",
            "hn_light", "hn_heavy",
        )
    ]
    region_detector = Node(
        package="abbsort_perception",
        executable="region_detector",
        name="region_detector",
        output="screen",
        parameters=[os.path.join(perception_share, "config", "region_detector.yaml")],
    )
    fsm = Node(
        package="abbsort_task",
        executable="sorting_fsm",
        name="sorting_fsm",
        output="screen",
        parameters=[
            os.path.join(task_share, "config", "sorting_layout.yaml"),
            moveit_config.to_dict(),
        ],
    )
    return LaunchDescription([
        region_detector,
        *weight_nodes,
        fsm,
    ])
