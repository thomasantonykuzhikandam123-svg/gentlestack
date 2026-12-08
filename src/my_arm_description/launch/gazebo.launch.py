import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
import xacro

def generate_launch_description():
    pkg_share = get_package_share_directory('my_arm_description')
    xacro_file = os.path.join(pkg_share, 'urdf', 'my_arm.urdf.xacro')
    robot_description = xacro.process_file(xacro_file).toxml()

    # Start Gazebo Fortress with an empty world, running (-r)
    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': '-r ' + os.path.join(get_package_share_directory('my_arm_description'), 'worlds', 'gentlestack.sdf')}.items(),
    )

    rsp = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
    )

    # Spawn the arm into Gazebo from the /robot_description topic
    spawn = Node(
        package='ros_gz_sim', executable='create',
        arguments=['-topic', 'robot_description', '-name', 'gentlestack_arm'],
    )
    clock_bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock'],
    )

    # Load the three controllers
    jsb  = Node(package='controller_manager', executable='spawner', arguments=['joint_state_broadcaster'])
    arm  = Node(package='controller_manager', executable='spawner', arguments=['arm_controller'])
    grip = Node(package='controller_manager', executable='spawner', arguments=['hand_controller'])

    return LaunchDescription([gz, rsp, spawn, clock_bridge, jsb, arm, grip])
