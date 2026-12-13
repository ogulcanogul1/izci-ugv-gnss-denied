from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node


def generate_launch_description():
    # Simülasyon saati (/clock) kullanımı
    use_sim_time_arg = DeclareLaunchArgument(
        name='use_sim_time',
        default_value='true',
        description='Use Gazebo simulation clock if true',
    )

    # Lifecycle düğümünü otomatik olarak configure + activate durumuna geçirir
    autostart_arg = DeclareLaunchArgument(
        name='autostart',
        default_value='true',
        description='Automatically transition safety_monitor to ACTIVE via lifecycle_manager',
    )

    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')

    safety_monitor_node = LifecycleNode(
        package='izci_navigation',
        executable='safety_monitor_node',
        name='safety_monitor',
        namespace='',
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen',
    )

    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_safety',
        parameters=[{
            'use_sim_time': use_sim_time,
            'autostart': autostart,
            'node_names': ['safety_monitor'],
            'bond_timeout': 4.0,
        }],
        output='screen',
    )

    return LaunchDescription([
        use_sim_time_arg,
        autostart_arg,
        safety_monitor_node,
        lifecycle_manager,
    ])
