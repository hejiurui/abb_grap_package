import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

def generate_launch_description():
    moveit_config = (
        MoveItConfigsBuilder('abb_irb1200_7_70', package_name='abb_irb1200_7_70_moveit_config')
        .robot_description(file_path='../../abbsort_description/urdf/abbsort.urdf.xacro')
        .robot_description_semantic(file_path='config/abb_irb1200_7_70.srdf.xacro')
        .robot_description_kinematics(file_path='config/kinematics.yaml')
        .joint_limits(file_path='config/joint_limits.yaml')
        .planning_pipelines(pipelines=['pilz_industrial_motion_planner'])
        .to_moveit_configs()
    )
    move_group = Node(
        package='moveit_ros_move_group', executable='move_group',
        parameters=[moveit_config.to_dict(), {'use_sim_time': True}],
        output='screen')
    return LaunchDescription([move_group])
