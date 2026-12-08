import os, yaml, xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    arm_pkg = get_package_share_directory('my_arm_description')
    moveit_pkg = get_package_share_directory('gentlestack_moveit_config')
    kinematics_yaml_path = os.path.join(moveit_pkg, 'config', 'kinematics.yaml')

    robot_description = xacro.process_file(
        os.path.join(arm_pkg, 'urdf', 'my_arm.urdf.xacro')).toxml()
    with open(os.path.join(moveit_pkg, 'config', 'gentlestack_arm.srdf')) as f:
        srdf = f.read()
    with open(os.path.join(moveit_pkg, 'config', 'servo.yaml')) as f:
        servo_params = yaml.safe_load(f)['servo_node']['ros__parameters']

    with open(kinematics_yaml_path) as f:
        kinematics_yaml = yaml.safe_load(f)

    servo_node = Node(
        package='moveit_servo',
        executable='servo_node_main',
        parameters=[
            servo_params,
            {'robot_description': robot_description},
            {'robot_description_semantic': srdf},
            {'robot_description_kinematics': kinematics_yaml},
        ],
        output='screen',
    )
    return LaunchDescription([servo_node])