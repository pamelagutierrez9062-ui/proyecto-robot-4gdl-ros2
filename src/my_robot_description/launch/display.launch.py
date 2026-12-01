import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import xacro

def generate_launch_description():
    pkg_share = get_package_share_directory('my_robot_description')
    pkg_task = get_package_share_directory('my_robot_task')
    xacro_file = os.path.join(pkg_share, 'urdf', 'robot.urdf.xacro')
    controllers_yaml = os.path.join(pkg_task, 'config', 'controllers.yaml')
    
    doc = xacro.process_file(xacro_file, mappings={'controllers_yaml': controllers_yaml})
    robot_desc = doc.toxml()

    return LaunchDescription([
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_desc}]
        ),
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            name='joint_state_publisher_gui',
            output='screen'
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen'
        )
    ])
