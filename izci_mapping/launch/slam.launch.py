import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    """ROS 2 Jazzy slam_toolbox Lifecycle düğümünü otomatik başlatır."""
    mapping_share = get_package_share_directory('izci_mapping')
    slam_toolbox_share = get_package_share_directory('slam_toolbox')
    default_params = os.path.join(
        mapping_share, 'config', 'slam_toolbox_online_async.yaml'
    )

    # Simülasyon saati (/clock) kullanımı
    use_sim_time_arg = DeclareLaunchArgument(
        name='use_sim_time',
        default_value='true',
        description='Use Gazebo simulation clock if true',
    )

    # slam_toolbox parametre dosyası yolu
    slam_params_arg = DeclareLaunchArgument(
        name='slam_params_file',
        default_value=default_params,
        description='Full path to slam_toolbox YAML parameters file',
    )

    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_toolbox_share, 'launch', 'online_async_launch.py')
        ),
        launch_arguments={
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'slam_params_file': LaunchConfiguration('slam_params_file'),
            'autostart': 'true',
            'use_lifecycle_manager': 'false',
        }.items(),
    )

    return LaunchDescription([
        use_sim_time_arg,
        slam_params_arg,
        slam_launch,
    ])
