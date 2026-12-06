import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    pkg_share = FindPackageShare('ur10e_with_gripper_description').find('ur10e_with_gripper_description')
    ur_sim_share = FindPackageShare('ur_simulation_gz').find('ur_simulation_gz')

    default_xacro_path = os.path.join(pkg_share, 'urdf', 'ur10e_with_gripper.urdf.xacro')
    controllers_file = os.path.join(pkg_share, 'config', 'controllers.yaml')

    description_file_arg = DeclareLaunchArgument(
        'description_file',
        default_value=default_xacro_path,
        description='Path to the robot URDF/Xacro file.'
    )

    robot_description_content = Command([
        FindExecutable(name='xacro'), ' ',
        LaunchConfiguration('description_file'), ' ',
        'simulation_controllers:=', controllers_file
    ])
    
    robot_description = {
        'robot_description': ParameterValue(robot_description_content, value_type=str)
    }

    # 1. Robot State Publisher
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[robot_description]
    )

    # 2. Gazebo Simulation (handles arm + arm controllers automatically)
    gazebo_launch = IncludeLaunchDescription(
        os.path.join(ur_sim_share, 'launch', 'ur_sim_control.launch.py'),
        launch_arguments={
            'ur_type': 'ur10e',
            'description_file': LaunchConfiguration('description_file'),
            'simulation_controllers': controllers_file
        }.items()
    )

    # 3. Spawner strictly for the Gripper Controller
    gripper_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['gripper_controller', '--controller-manager', '/controller_manager'],
    )

    return LaunchDescription([
        description_file_arg,
        robot_state_publisher_node,
        gazebo_launch,
        gripper_controller_spawner,
    ])