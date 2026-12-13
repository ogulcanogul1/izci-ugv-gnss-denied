import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Statik referans haritasını nav2_map_server ve lifecycle_manager ile yayınlar."""
    mapping_share = get_package_share_directory('izci_mapping')
    default_map_path = os.path.join(mapping_share, 'maps', 'tactical_compound.yaml')

    # Simülasyon saati (/clock) kullanımı
    use_sim_time_arg = DeclareLaunchArgument(
        name='use_sim_time',
        default_value='true',
        description='Use Gazebo simulation clock if true',
    )

    # Yüklenecek harita YAML dosyası tam yolu
    map_arg = DeclareLaunchArgument(
        name='map',
        default_value=default_map_path,
        description='Full path to map YAML file to load',
    )

    use_sim_time = LaunchConfiguration('use_sim_time')
    map_yaml = LaunchConfiguration('map')

    map_server_node = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        parameters=[{
            'use_sim_time': use_sim_time,
            'yaml_filename': map_yaml,
        }],
        output='screen',
    )

    lifecycle_manager_node = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_map',
        parameters=[{
            'use_sim_time': use_sim_time,
            'autostart': True,
            'node_names': ['map_server'],
            'bond_timeout': 4.0,
        }],
        output='screen',
    )

    return LaunchDescription([
        use_sim_time_arg,
        map_arg,
        map_server_node,
        lifecycle_manager_node,
    ])
