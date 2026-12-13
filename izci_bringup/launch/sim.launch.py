import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """İZCİ İKA'yı Gazebo Harmonic simülasyonunda başlatır ve ROS 2 köprüsünü kurar.

    Başlatılan bileşenler:
    1. Gazebo Harmonic (`flat_test.sdf` veya dışarıdan verilen `world` dosyası ile).
    2. `robot_state_publisher` (`use_sim_time: True`, Xacro → URDF).
    3. `ros_gz_sim create`: Robotu `/robot_description` üzerinden Gazebo sahnesine spawn eder.
    4. `ros_gz_bridge parameter_bridge`: `gz_bridge.yaml` ile Gazebo ↔ ROS 2 topic köprüsünü kurar.
    5. `wheel_odometry_node` (`izci_controller`): `/joint_states` üzerinden `/izci/wheel_odom` hesaplar.

    Returns:
        LaunchDescription: Gazebo simülasyon ortamı ve köprü düğümlerini içeren başlatma tanımı.
    """
    desc_share = get_package_share_directory('izci_description')
    bringup_share = get_package_share_directory('izci_bringup')
    ros_gz_sim_share = get_package_share_directory('ros_gz_sim')

    default_model_path = os.path.join(desc_share, 'urdf', 'izci.urdf.xacro')
    default_world_path = os.path.join(desc_share, 'worlds', 'flat_test.sdf')
    bridge_config_path = os.path.join(bringup_share, 'config', 'gz_bridge.yaml')

    # Gazebo Harmonic dünya dosyası tam yolu
    world_arg = DeclareLaunchArgument(
        name='world',
        default_value=default_world_path,
        description='Absolute path to Gazebo Harmonic SDF world file',
    )

    # Tahrik tekerlekleri yüzey sürtünme katsayısı
    terrain_mu_arg = DeclareLaunchArgument(
        name='terrain_mu',
        default_value='1.0',
        description='Drive wheel surface friction coefficient',
    )

    # 360 derece 2D GPU LiDAR sensörünü Xacro içinde etkinleştirir
    enable_lidar_arg = DeclareLaunchArgument(
        name='enable_lidar',
        default_value='true',
        description='Enable 360-degree 2D GPU LiDAR sensor on the mast',
    )

    robot_description = ParameterValue(
        Command([
            'xacro ', default_model_path,
            ' is_sim:=true',
            ' terrain_mu:=', LaunchConfiguration('terrain_mu'),
            ' enable_lidar:=', LaunchConfiguration('enable_lidar'),
        ]),
        value_type=str,
    )

    gz_resource_path = AppendEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=os.path.dirname(desc_share),
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_share, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={
            'gz_args': ['-r ', LaunchConfiguration('world')],
        }.items(),
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True,
        }],
    )

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', 'izci_ugv',
            '-topic', 'robot_description',
            '-z', '0.05',
        ],
        output='screen',
    )

    gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{
            'config_file': bridge_config_path,
            'use_sim_time': True,
        }],
        output='screen',
    )

    return LaunchDescription([
        gz_resource_path,
        world_arg,
        terrain_mu_arg,
        enable_lidar_arg,
        gazebo,
        robot_state_publisher,
        spawn_robot,
        gz_bridge,
    ])
