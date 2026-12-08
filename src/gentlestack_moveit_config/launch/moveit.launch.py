import os, yaml, xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def load_yaml(package_name, file_name):
    file_path = os.path.join(get_package_share_directory(package_name), 'config', file_name)
    with open(file_path) as f:
        return yaml.safe_load(f)

def generate_launch_description():
    arm_pkg = get_package_share_directory('my_arm_description')
    moveit_pkg = get_package_share_directory('gentlestack_moveit_config')

    robot_description = xacro.process_file(
        os.path.join(arm_pkg, 'urdf', 'my_arm.urdf.xacro')).toxml()

    srdf_path = os.path.join(moveit_pkg, 'config', 'gentlestack_arm.srdf')
    with open(srdf_path) as f:
        srdf = f.read()

    kinematics = load_yaml('gentlestack_moveit_config', 'kinematics.yaml')
    joint_limits_yaml = load_yaml('gentlestack_moveit_config', 'joint_limits.yaml')
    moveit_controllers = load_yaml('gentlestack_moveit_config', 'moveit_controllers.yaml')

    request_adapters = (
        "default_planner_request_adapters/AddTimeOptimalParameterization "
        "default_planner_request_adapters/FixWorkspaceBounds "
        "default_planner_request_adapters/FixStartStateBounds "
        "default_planner_request_adapters/FixStartStateCollision "
        "default_planner_request_adapters/FixStartStatePathConstraints"
    )

    move_group_params = {
        'robot_description': robot_description,
        'robot_description_semantic': srdf,
        'robot_description_kinematics': kinematics,
        'robot_description_planning': joint_limits_yaml,
        'use_sim_time': True,
        'default_planning_pipeline': 'ompl',
        'planning_pipelines': ['ompl'],
        'ompl.planning_plugin': 'ompl_interface/OMPLPlanner',
        'ompl.request_adapters': request_adapters,
        'ompl.start_state_max_bounds_error': 0.1,
        'trajectory_execution.allowed_start_tolerance': 0.05,
        'moveit_manage_controllers': True,
    }
    move_group_params.update(moveit_controllers)

    move_group = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        parameters=[move_group_params],
    )

    rviz = Node(
        package='rviz2', executable='rviz2',
        parameters=[{
            'robot_description': robot_description,
            'robot_description_semantic': srdf,
            'robot_description_kinematics': kinematics,
            'use_sim_time': True
        }],
    )

    
    return LaunchDescription([move_group, rviz])