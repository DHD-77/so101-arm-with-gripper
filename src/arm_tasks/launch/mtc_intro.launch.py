from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

def generate_launch_description():
    moveit_config = MoveItConfigsBuilder(
        "ur10e_with_gripper",
        package_name="ur10e_with_gripper_new_moveit_config",
    ).to_moveit_configs()

    node = Node(
    package="arm_tasks",
    executable="mtc_intro",
    output="screen",
    parameters=[
        moveit_config.robot_description,
        moveit_config.robot_description_semantic,
        moveit_config.robot_description_kinematics,
        moveit_config.planning_pipelines,
    ],
)
    return LaunchDescription([node])
