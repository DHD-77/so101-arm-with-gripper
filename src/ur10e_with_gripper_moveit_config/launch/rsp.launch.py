import os
from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import generate_rsp_launch


def generate_launch_description():
    urdf_path = os.path.join(
        get_package_share_directory('ur10e_with_gripper_description'),
        'urdf',
        'ur10e_with_gripper.urdf.xacro'
    )

    moveit_config = (
        MoveItConfigsBuilder('ur10e_with_gripper', package_name='ur10e_with_gripper_moveit_config')
        .robot_description(file_path=urdf_path)
        .to_moveit_configs()
    )
    
    return generate_rsp_launch(moveit_config)