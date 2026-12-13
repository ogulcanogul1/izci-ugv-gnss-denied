import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Özel C++ kinematik kontrolcümüz için simple_velocity_controller mı,
    # yoksa hazır diff_drive_controller mı yükleneceğini seçen argüman
    use_custom_controller_arg = DeclareLaunchArgument(
        name='use_custom_controller',
        default_value='true',
        description='true: simple_velocity_controller, false: diff_drive_controller',
    )

    # Simülasyon saati kullanımı (/clock topiği ile senkronizasyon için)
    use_sim_time_arg = DeclareLaunchArgument(
        name='use_sim_time',
        default_value='true',
        description='Use Gazebo simulation clock if true',
    )

    # EKF aktifken differential_controller'ın odom->base_footprint TF yayınını kapatma anahtarı
    publish_tf_arg = DeclareLaunchArgument(
        name='publish_tf',
        default_value='true',
        description='Publish odom->base_footprint TF from differential_controller',
    )

    # v2.0 çoklu hız kaynağı hakemi (v1.0 geriye dönük uyumu için varsayılan false)
    use_twist_mux_arg = DeclareLaunchArgument(
        name='use_twist_mux',
        default_value='false',
        description='Launch twist_mux arbitrator to multiplex nav/mission/teleop onto /izci/cmd_vel',
    )

    use_custom = LaunchConfiguration('use_custom_controller')
    use_sim_time = LaunchConfiguration('use_sim_time')
    publish_tf = LaunchConfiguration('publish_tf')
    use_twist_mux = LaunchConfiguration('use_twist_mux')

    ctrl_share = get_package_share_directory('izci_controller')
    twist_mux_topics = os.path.join(ctrl_share, 'config', 'twist_mux_topics.yaml')
    twist_mux_locks = os.path.join(ctrl_share, 'config', 'twist_mux_locks.yaml')

    # 1) Encoder durumlarını /joint_states topiğine yayınlayan broadcaster
    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            '--controller-manager', '/controller_manager',
        ],
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen',
    )

    # 2a) Özel kontrolcü modu: [sağ, sol] rad/s komut alan JointGroupVelocityController
    simple_velocity_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'simple_velocity_controller',
            '--controller-manager', '/controller_manager',
        ],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(use_custom),
        output='screen',
    )

    # 2a-ek) C++17 Eigen3 ters kinematik hız kontrolcüsü (/izci/cmd_vel -> [sağ, sol] rad/s)
    differential_controller_node = Node(
        package='izci_controller',
        executable='differential_controller_node',
        name='differential_controller',
        parameters=[{
            'use_sim_time': use_sim_time,
            'publish_tf': publish_tf,
        }],
        condition=IfCondition(use_custom),
        output='screen',
    )

    # 2b) Üretim modu: gerçek zamanlı 100 Hz diff_drive_controller (use_custom_controller:=false iken)
    diff_drive_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'diff_drive_controller',
            '--controller-manager', '/controller_manager',
            '--controller-ros-args',
            '-r /diff_drive_controller/cmd_vel:=/izci/cmd_vel -r /diff_drive_controller/odom:=/izci/odom_wheel',
        ],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=UnlessCondition(use_custom),
        output='screen',
    )

    # 3) Opsiyonel twist_mux hakemi (/cmd_vel_nav, /cmd_vel_mission, /cmd_vel_teleop -> /izci/cmd_vel)
    twist_mux_node = Node(
        package='twist_mux',
        executable='twist_mux',
        name='twist_mux',
        parameters=[
            twist_mux_topics,
            twist_mux_locks,
            {'use_sim_time': use_sim_time},
        ],
        remappings=[('cmd_vel_out', '/izci/cmd_vel')],
        condition=IfCondition(use_twist_mux),
        output='screen',
    )

    return LaunchDescription([
        use_custom_controller_arg,
        use_sim_time_arg,
        publish_tf_arg,
        use_twist_mux_arg,
        joint_state_broadcaster_spawner,
        simple_velocity_spawner,
        differential_controller_node,
        diff_drive_spawner,
        twist_mux_node,
    ])
