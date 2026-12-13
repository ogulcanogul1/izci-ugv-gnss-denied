import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Simülasyon saati kullanımı (/clock ile senkronizasyon)
    use_sim_time_arg = DeclareLaunchArgument(
        name='use_sim_time',
        default_value='true',
        description='Use Gazebo simulation clock if true',
    )

    # EKF odom0 giriş topiği: v1.0 hata testlerinde /izci/odom_noisy, v2.0 üretimde /izci/odom_wheel
    odom_topic_arg = DeclareLaunchArgument(
        name='odom_topic',
        default_value='/izci/odom_noisy',
        description='Odometry topic fed into EKF odom0',
    )

    use_sim_time = LaunchConfiguration('use_sim_time')
    odom_topic = LaunchConfiguration('odom_topic')
    loc_share = get_package_share_directory('izci_localization')
    ekf_config_path = os.path.join(loc_share, 'config', 'ekf_gnss_denied.yaml')

    # 1) Ham /imu/out mesajını imu_link frame'i ve güvenli kovaryanslarla /imu/ekf'e aktarır
    imu_republisher_node = Node(
        package='izci_localization',
        executable='imu_republisher_node',
        name='imu_republisher',
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen',
    )

    # 2) Sıfırdan yazdığımız 1B Bayes/Kalman yaw hızı filtresi (/izci/yaw_rate_filtered)
    kalman_yaw_filter_node = Node(
        package='izci_localization',
        executable='kalman_yaw_filter_node',
        name='kalman_yaw_filter',
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen',
    )

    # 3) robot_localization 15-durumlu EKF düğümü (/odometry/filtered + odom -> base_footprint TF)
    ekf_filter_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        parameters=[
            ekf_config_path,
            {
                'use_sim_time': use_sim_time,
                'odom0': odom_topic,
            },
        ],
        output='screen',
    )

    return LaunchDescription([
        use_sim_time_arg,
        odom_topic_arg,
        imu_republisher_node,
        kalman_yaw_filter_node,
        ekf_filter_node,
    ])
