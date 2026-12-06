import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    pkg_mecanum = get_package_share_directory('mecanum_base')
    pkg_sllidar = get_package_share_directory('sllidar_ros2')
    pkg_nav2 = get_package_share_directory('nav2_bringup')
    nav2_params = os.path.join(pkg_mecanum, 'config', 'nav2_params.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'map',
            default_value=os.path.expanduser('~/ros2_ws/maps/map.yaml'),
            description='Đường dẫn đầy đủ tới file bản đồ .yaml'
        ),

        # 1. Base Stack (URDF + Mecanum Driver + EKF)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_mecanum, 'launch', 'agv_base.launch.py')
            )
        ),

        # 2. RPLIDAR C1 Driver
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_sllidar, 'launch', 'sllidar_c1_launch.py')
            ),
            launch_arguments={'serial_port': os.environ.get('AGV_LIDAR_DEV', '/dev/rplidar')}.items()
        ),

        # 3. Nav2 Bringup Stack (AMCL, Costmaps, Planner, DWB Controller, BT Navigator)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_nav2, 'launch', 'bringup_launch.py')
            ),
            launch_arguments={
                'map': LaunchConfiguration('map'),
                'params_file': nav2_params,
                'use_sim_time': 'false',
                'autostart': 'true'
            }.items()
        ),
    ])
