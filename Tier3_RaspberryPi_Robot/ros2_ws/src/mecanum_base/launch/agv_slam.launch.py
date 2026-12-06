import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    pkg_mecanum = get_package_share_directory('mecanum_base')
    pkg_sllidar = get_package_share_directory('sllidar_ros2')
    robot_dir = os.environ.get('AGV_ROBOT_DIR', os.path.expanduser('~/robot'))
    config_dir = os.environ.get('AGV_ROBOT_CONFIG_DIR', os.path.join(robot_dir, 'config'))
    slam_config = os.path.join(config_dir, 'slam_toolbox.yaml')

    return LaunchDescription([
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

        # 3. SLAM Toolbox (Async Online Mapping)
        Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[slam_config]
        ),
    ])
