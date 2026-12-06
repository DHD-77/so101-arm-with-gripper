import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import xacro
import yaml

def sanitize_parameter_value(val):
    """Recursively convert tuples or unsupported types to lists/primitives for ROS 2 parameters."""
    if isinstance(val, tuple):
        return [sanitize_parameter_value(x) for x in val]
    elif isinstance(val, dict):
        return {k: sanitize_parameter_value(v) for k, v in val.items()}
    elif isinstance(val, list):
        return [sanitize_parameter_value(v) for v in val]
    return val

def load_yaml(package_name, file_path):
    package_path = get_package_share_directory(package_name)
    full_path = os.path.join(package_path, file_path)
    if os.path.exists(full_path):
        with open(full_path, 'r') as file:
            try:
                data = yaml.safe_load(file)
                if isinstance(data, dict):
                    return sanitize_parameter_value(data)
            except Exception:
                pass
    return {}

def generate_launch_description():
    desc_pkg = get_package_share_directory('ur10e_with_gripper_description')
    moveit_pkg = get_package_share_directory('ur10e_with_gripper_moveit_config')

    # 1. Load Robot Description (URDF/Xacro)
    xacro_path = os.path.join(desc_pkg, 'urdf', 'ur10e_with_gripper.urdf.xacro')
    robot_description_config = xacro.process_file(xacro_path)
    robot_description = {'robot_description': robot_description_config.toxml()}

    # 2. Load Semantic Description (SRDF)
    srdf_path = os.path.join(moveit_pkg, 'config', 'ur10e_with_gripper.srdf')
    with open(srdf_path, 'r') as file:
        robot_description_semantic = {'robot_description_semantic': file.read()}

    # 3. Load Configs Safely with Sanitization
    kinematics_yaml = load_yaml('ur10e_with_gripper_moveit_config', 'config/kinematics.yaml')
    joint_limits_yaml = load_yaml('ur10e_with_gripper_moveit_config', 'config/joint_limits.yaml')
    
    controllers_yaml = load_yaml('ur10e_with_gripper_moveit_config', 'config/moveit_controllers.yaml')
    moveit_controllers = {
        'moveit_simple_controller_manager': controllers_yaml,
        'moveit_controller_manager': 'moveit_simple_controller_manager/MoveItSimpleControllerManager',
    }

    # Planning pipelines
    ompl_planning_pipeline = {
        'planning_plugin': 'ompl_interface/OMPLPlanner',
        'request_adapters': 'default_planner_request_adapters/AddTimeOptimalParameterization '
                            'default_planner_request_adapters/ResolveConstraintFrames '
                            'default_planner_request_adapters/FixWorkspaceBounds '
                            'default_planner_request_adapters/FixStartStateBounds '
                            'default_planner_request_adapters/FixStartStateCollision '
                            'default_planner_request_adapters/FixStartStatePathConstraints',
        'start_state_max_bounds_error': 0.1,
    }
    ompl_planning_yaml = load_yaml('ur10e_with_gripper_moveit_config', 'config/ompl_planning.yaml')
    if ompl_planning_yaml:
        ompl_planning_pipeline.update(ompl_planning_yaml)

    # 4. Nodes to Launch
    
    # Robot State Publisher
    rsp_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='both',
        parameters=[robot_description],
    )

    # Move Group Node
    move_group_node = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        output='screen',
        parameters=[
            robot_description,
            robot_description_semantic,
            kinematics_yaml,
            joint_limits_yaml,
            moveit_controllers,
            ompl_planning_pipeline,
            {'use_sim_time': True},
        ],
    )

    # RViz Visualization
    rviz_config_file = os.path.join(moveit_pkg, 'config', 'moveit.rviz')
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_file],
        parameters=[
            robot_description,
            robot_description_semantic,
            kinematics_yaml,
            joint_limits_yaml,
            ompl_planning_pipeline,
            {'use_sim_time': True},
        ],
    )

    return LaunchDescription([
        rsp_node,
        move_group_node,
        rviz_node,
    ])