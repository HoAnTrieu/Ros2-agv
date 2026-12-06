import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    pkg_dir = get_package_share_directory('mecanum_base')
    robot_dir = os.environ.get('AGV_ROBOT_DIR', os.path.expanduser('~/robot'))
    urdf_path = os.path.join(robot_dir, 'agv.urdf')
    if not os.path.exists(urdf_path):
        urdf_path = os.path.join(pkg_dir, 'urdf', 'agv.urdf')
    ekf_config = os.path.join(pkg_dir, 'config', 'ekf.yaml')
    config_dir = os.environ.get('AGV_ROBOT_CONFIG_DIR', os.path.join(robot_dir, 'config'))
    kinematics_config = os.path.join(config_dir, 'kinematics.yaml')

    with open(urdf_path, 'r', encoding='utf-8') as f:
        robot_desc = f.read()

    return LaunchDescription([
        DeclareLaunchArgument(
            'serial_port',
            default_value=os.environ.get('AGV_SERIAL_DEV', '/dev/esp32'),
            description='Cổng kết nối serial với ESP32'
        ),

        # 1. Robot State Publisher (URDF: base_footprint -> base_link -> laser, imu_link)
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_desc}]
        ),

        # 2. Mecanum Base Driver Node
        Node(
            package='mecanum_base',
            executable='mecanum_base_node',
            name='mecanum_base_node',
            output='screen',
            parameters=[
                {
                    'serial_port': LaunchConfiguration('serial_port'),
                    'baudrate': 115200,
                    'counts_per_meter': 5173.75,
                    'cpr': 1320.0,
                    'half_wheelbase_lx': 0.080,
                    'half_track_ly': 0.095,
                    'wheel_radius': 0.0394,
                    'linear_correction_factor': 1.0,
                    'strafe_correction_factor': 1.0,
                    'angular_correction_factor': 1.0,
                    'deadband_trans': 12.0,
                    'deadband_rot': 24.0,
                    'deadband_strafe': 28.0,
                    'max_pwm': 75.0,
                    'max_vx': 0.50,
                    'max_vy': 0.65,
                    'max_wz': 2.0,
                    'cmd_vel_timeout': 0.35,
                    'odom_frame': 'odom',
                    'base_frame': 'base_footprint',
                    'imu_frame': 'imu_link'
                },
                kinematics_config
            ]
        ),

        # 3. EKF Sensor Fusion Node (robot_localization)
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[ekf_config],
            remappings=[
                ('odometry/filtered', '/odometry/filtered')
            ]
        ),
    ])
