import os
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    pkg_desc = get_package_share_directory('my_robot_description')
    pkg_task = get_package_share_directory('my_robot_task')
    pkg_ros_gz = get_package_share_directory('ros_gz_sim')

    xacro_file = os.path.join(pkg_desc, 'urdf', 'robot.urdf.xacro')
    controllers_yaml = os.path.join(pkg_task, 'config', 'controllers.yaml')
    robot_description = {
        'robot_description': xacro.process_file(
            xacro_file,
            mappings={'controllers_yaml': controllers_yaml}
        ).toxml()
    }
    world_file = os.path.join(pkg_desc, 'worlds', 'celda.sdf')

    # 1. Gazebo Harmonic con el mundo de la celda de trabajo
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_ros_gz, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': f'-r {world_file}'}.items()
    )

    # 2. Robot State Publisher (TF2)
    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[robot_description, {'use_sim_time': True}]
    )

    # 3. Spawnear robot en Gazebo
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description', '-name', 'my_robot', '-z', '0.0'],
        output='screen'
    )

    # 4. Puente ROS 2 <-> Gazebo (Reloj, Camara y 12 topicos de succion)
    cubos = ['cubo_rojo_1', 'cubo_rojo_2', 'cubo_verde_1', 'cubo_verde_2', 'cubo_azul_1', 'cubo_azul_2']
    bridge_args = [
        '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        '/camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
    ]
    for c in cubos:
        bridge_args.append(f'/gripper/{c}/attach@std_msgs/msg/Empty]gz.msgs.Empty')
        bridge_args.append(f'/gripper/{c}/detach@std_msgs/msg/Empty]gz.msgs.Empty')

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=bridge_args,
        output='screen'
    )

    # 5. Spawners de ros2_control
    jsb_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--param-file', controllers_yaml],
        output='screen'
    )

    arm_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['arm_controller', '--param-file', controllers_yaml],
        output='screen'
    )

    # 6. Nodos de Vision+IA y Maquina de Estados (arrancan tras cargar controladores)
    vision_node = Node(
        package='my_robot_vision',
        executable='vision_node',
        output='screen',
        parameters=[{'use_sim_time': True}]
    )

    task_node = Node(
        package='my_robot_task',
        executable='task_node',
        output='screen',
        parameters=[{'use_sim_time': True}]
    )

    delayed_nodes = TimerAction(
        period=5.0,
        actions=[jsb_spawner, arm_spawner, vision_node, task_node]
    )

    return LaunchDescription([
        gazebo,
        rsp,
        spawn_robot,
        bridge,
        delayed_nodes
    ])
