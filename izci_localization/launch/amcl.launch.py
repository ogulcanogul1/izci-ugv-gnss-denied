import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Bilinen haritada nav2_map_server + nav2_amcl küresel lokalizasyonunu başlatır."""
    loc_share = get_package_share_directory('izci_localization')
    mapping_share = get_package_share_directory('izci_mapping')

    default_amcl_yaml = os.path.join(loc_share, 'config', 'amcl_gnss_denied.yaml')
    default_map_yaml = os.path.join(mapping_share, 'maps', 'tactical_compound.yaml')

    # Simülasyon saati (/clock) kullanımı
    use_sim_time_arg = DeclareLaunchArgument(
        name='use_sim_time',
        default_value='true',
        description='Use Gazebo simulation clock if true',
    )

    # Statik harita YAML dosyası
    map_arg = DeclareLaunchArgument(
        name='map',
        default_value=default_map_yaml,
        description='Full path to map YAML file',
    )

    # AMCL parametre dosyası
    params_file_arg = DeclareLaunchArgument(
        name='params_file',
        default_value=default_amcl_yaml,
        description='Full path to AMCL YAML parameters file',
    )

    use_sim_time = LaunchConfiguration('use_sim_time')
    map_yaml = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')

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

    amcl_node = Node(
        package='nav2_amcl',
        executable='amcl',
        name='amcl',
        parameters=[
            params_file,
            {'use_sim_time': use_sim_time},
        ],
        output='screen',
    )

    lifecycle_manager_node = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_localization',
        parameters=[{
            'use_sim_time': use_sim_time,
            'autostart': True,
            'node_names': ['map_server', 'amcl'],
            'bond_timeout': 4.0,
        }],
        output='screen',
    )

    return LaunchDescription([
        use_sim_time_arg,
        map_arg,
        params_file_arg,
        map_server_node,
        amcl_node,
        lifecycle_manager_node,
    ])
