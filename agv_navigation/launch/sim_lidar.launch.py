import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    pkg_agv = get_package_share_directory('agv_navigation')
    pkg_gazebo = get_package_share_directory('gazebo_ros')

    urdf_file = os.path.join(pkg_agv, 'urdf', 'agv_lidar.urdf')
    rviz_config = os.path.join(pkg_agv, 'rviz', 'agv_lidar.rviz')

    with open(urdf_file, 'r') as f:
        robot_desc = f.read()

    # 1. Publicar TF y modelo 3D del AGV
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_desc, 'use_sim_time': True}],
        output='screen'
    )

    # 2. Abrir Gazebo
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo, 'launch', 'gazebo.launch.py')
        )
    )

    # 3. Insertar el AGV en Gazebo
    spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-topic', 'robot_description', '-entity', 'agv_ackermann'],
        output='screen'
    )

    # 4. Nodo detector de obstáculos (frente en 0° para el URDF)
    obstacle_detector = Node(
        package='agv_navigation',
        executable='obstacle_detector_node',
        parameters=[{'front_offset_deg': 0.0, 'use_sim_time': True}],
        output='screen'
    )

    # 5. Abrir RViz2 ya configurado
    rviz2 = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
        output='screen'
    )

    return LaunchDescription([
        robot_state_publisher,
        gazebo,
        spawn_entity,
        obstacle_detector,
        rviz2
    ])
