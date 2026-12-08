from launch import LaunchDescription
from launch_ros.actions import Node
import xacro, os

def generate_launch_description():
    xacro_file = os.path.join(
        os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
        'urdf', 'my_arm.urdf.xacro'
    )
    robot_description = xacro.process_file(xacro_file).toxml()

    return LaunchDescription([
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description}],
        ),
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
        ),
    ])
