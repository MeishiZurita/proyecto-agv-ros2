import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_agv = get_package_share_directory('agv_navigation')
    pkg_sllidar = get_package_share_directory('sllidar_ros2')

    urdf_file = os.path.join(pkg_agv, 'urdf', 'agv_lidar.urdf')
    rviz_config = os.path.join(pkg_agv, 'rviz', 'agv_lidar.rviz')

    with open(urdf_file, 'r') as f:
        robot_desc = f.read()

    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz',
        default_value='true',
        description='Abrir RViz2 para visualización en vivo'
    )

    # 1. Publicar TF y modelo 3D del AGV
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_desc, 'use_sim_time': False}],
        output='screen'
    )

    # 2. Rotar 180° (pi rad) la vista del LiDAR físico respecto al chasis en RViz2
    laser_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=[
            '--x', '0', '--y', '0', '--z', '0',
            '--yaw', '3.14159', '--pitch', '0', '--roll', '0',
            '--frame-id', 'laser', '--child-frame-id', 'laser_real'
        ],
        output='screen'
    )

    # 3. Driver del RPLIDAR C1 usando el marco rotado
    sllidar = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_sllidar, 'launch', 'sllidar_c1_launch.py')
        ),
        launch_arguments={
            'serial_port': '/dev/rplidar',
            'frame_id': 'laser_real'
        }.items()
    )

    # 4. Detector de obstáculos (frente en el lado del triángulo: 180°)
    obstacle_detector = Node(
        package='agv_navigation',
        executable='obstacle_detector_node',
        parameters=[{'front_offset_deg': 180.0, 'use_sim_time': False}],
        output='screen'
    )

    # 5. RViz2 preconfigurado
    rviz2 = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        condition=IfCondition(LaunchConfiguration('use_rviz')),
        output='screen'
    )

    return LaunchDescription([
        use_rviz_arg,
        robot_state_publisher,
        laser_tf,
        sllidar,
        obstacle_detector,
        rviz2
    ])
