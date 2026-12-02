import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_agv = get_package_share_directory('agv_navigation')
    pkg_realsense = get_package_share_directory('realsense2_camera')

    # Por defecto sin RViz2 para mantener el sistema ligero en pista
    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz',
        default_value='false',
        description='Abrir RViz2 junto con el sistema completo'
    )

    # 1. LiDAR físico (RPLIDAR C1) + URDF + TF rotada 180° + obstacle_detector_node
    real_lidar = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_agv, 'launch', 'real_lidar.launch.py')
        ),
        launch_arguments={
            'use_rviz': LaunchConfiguration('use_rviz')
        }.items()
    )

    # 2. Cámara Intel RealSense D435i en modo ligero (640x480 a 15 FPS, solo RGB)
    realsense = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_realsense, 'launch', 'rs_launch.py')
        ),
        launch_arguments={
            'enable_depth': 'false',
            'enable_infra1': 'false',
            'enable_infra2': 'false',
            'enable_gyro': 'false',
            'enable_accel': 'false',
            'rgb_camera.color_profile': '640x480x15'
        }.items()
    )

    # 3. Detector de carril (arranca 3 segundos después para dar tiempo a la cámara)
    lane_detector = TimerAction(
        period=3.0,
        actions=[
            Node(
                package='agv_navigation',
                executable='lane_detector_node',
                output='screen'
            )
        ]
    )

    return LaunchDescription([
        use_rviz_arg,
        real_lidar,
        realsense,
        lane_detector
    ])
