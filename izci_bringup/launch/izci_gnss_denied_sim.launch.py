import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context, *args, **kwargs):
    terrain = LaunchConfiguration('terrain').perform(context).lower()
    maneuver = LaunchConfiguration('maneuver').perform(context).lower()
    use_ekf = LaunchConfiguration('use_ekf').perform(context).lower() == 'true'
    use_rviz = LaunchConfiguration('use_rviz').perform(context).lower() == 'true'
    duration_sec = float(LaunchConfiguration('duration_sec').perform(context))

    # Arazi profiline göre dünya dosyası, sürtünme katsayısı ve patinaj gürültüsü
    if terrain == 'rough':
        terrain_mu = '0.45'
        slip_noise_std = 0.030
        world_filename = 'rough_terrain.sdf'
    elif terrain == 'split_mu':
        terrain_mu = '0.50'
        slip_noise_std = 0.025
        world_filename = 'split_mu_proving_ground.sdf'
    elif terrain == 'soil':
        terrain_mu = '0.35'
        slip_noise_std = 0.025
        world_filename = 'loose_soil_terrain.sdf'
    else:
        terrain_mu = '1.0'
        slip_noise_std = 0.005
        world_filename = 'asphalt_proving_ground.sdf'

    bringup_share = get_package_share_directory('izci_bringup')
    ctrl_share = get_package_share_directory('izci_controller')
    loc_share = get_package_share_directory('izci_localization')
    desc_share = get_package_share_directory('izci_description')
    world_path = os.path.join(desc_share, 'worlds', world_filename)

    actions = []

    # 1) Gazebo Harmonic + robot_state_publisher + ros_gz_bridge
    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_share, 'launch', 'sim.launch.py')
        ),
        launch_arguments={
            'world': world_path,
            'terrain_mu': terrain_mu,
        }.items(),
    )
    actions.append(sim_launch)

    # 2) ros2_control spawner + C++ DifferentialController (EKF aktifse publish_tf=false!)
    controller_launch = TimerAction(
        period=3.0,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(ctrl_share, 'launch', 'controller.launch.py')
                ),
                launch_arguments={
                    'use_custom_controller': 'true',
                    'use_sim_time': 'true',
                    'publish_tf': 'false' if use_ekf else 'true',
                }.items(),
            ),
            # Arazi kayması ve kalibrasyon sapmalı gürültülü tekerlek odometrisi
            Node(
                package='izci_controller',
                executable='noisy_odometry_node',
                name='noisy_odometry_node',
                parameters=[{
                    'use_sim_time': True,
                    'slip_noise_std': slip_noise_std,
                }],
                output='screen',
            ),
        ],
    )
    actions.append(controller_launch)

    # 3) Lokalizasyon katmanı: imu_republisher + 1B Kalman + 15-durumlu EKF
    if use_ekf:
        loc_launch = TimerAction(
            period=4.0,
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        os.path.join(loc_share, 'launch', 'localization.launch.py')
                    ),
                    launch_arguments={'use_sim_time': 'true'}.items(),
                ),
            ],
        )
        actions.append(loc_launch)

    # 4) Görev & Analiz katmanı: TF2 kule sorgulayıcı + 3'lü GNSS-Denied değerlendirici
    eval_nodes = TimerAction(
        period=5.0,
        actions=[
            Node(
                package='izci_mission_eval',
                executable='tf_mast_inspector',
                name='tf_mast_inspector',
                parameters=[{'use_sim_time': True}],
                output='screen',
            ),
            Node(
                package='izci_mission_eval',
                executable='gnss_denied_evaluator',
                name='gnss_denied_evaluator',
                parameters=[{'use_sim_time': True}],
                output='screen',
            ),
        ],
    )
    actions.append(eval_nodes)

    # 5) Otomatik taktik devriye sürücüsü (maneuver != 'none' ise 7. saniyede başlar)
    if maneuver != 'none':
        patrol_node = TimerAction(
            period=7.0,
            actions=[
                Node(
                    package='izci_mission_eval',
                    executable='patrol_commander',
                    name='patrol_commander',
                    parameters=[{
                        'use_sim_time': True,
                        'maneuver': maneuver,
                        'duration_sec': duration_sec,
                    }],
                    output='screen',
                ),
            ],
        )
        actions.append(patrol_node)

    # 6) Opsiyonel RViz2 görselleştirme (3'lü GNSS-Denied yörünge profili)
    if use_rviz:
        rviz_config = os.path.join(desc_share, 'rviz', 'gnss_denied_mission.rviz')
        rviz_env = dict(os.environ)
        if os.path.exists('/dev/dxg'):
            rviz_env['LIBGL_ALWAYS_SOFTWARE'] = '1'
            rviz_env['QT_X11_NO_MITSHM'] = '1'
        actions.append(
            TimerAction(
                period=5.0,
                actions=[
                    Node(
                        package='rviz2',
                        executable='rviz2',
                        arguments=['-d', rviz_config],
                        parameters=[{'use_sim_time': True}],
                        additional_env=rviz_env,
                        output='screen',
                    ),
                ],
            )
        )

    return actions


def generate_launch_description():
    return LaunchDescription([
        # Arazi tipi: 'asphalt', 'soil', 'split_mu' (asimetrik) veya 'rough' (3B mesh)
        DeclareLaunchArgument(
            name='terrain',
            default_value='soil',
            description='Terrain profile: asphalt, soil, split_mu, or rough',
        ),
        # Devriye manevrası: 'figure8', 'square', 'slalom' veya 'none' (manuel teleop)
        DeclareLaunchArgument(
            name='maneuver',
            default_value='figure8',
            description='Patrol maneuver: figure8, square, slalom, or none',
        ),
        # 15-durumlu robot_localization EKF etkinleştirme anahtarı
        DeclareLaunchArgument(
            name='use_ekf',
            default_value='true',
            description='Enable 15-state robot_localization EKF',
        ),
        # RViz2 penceresini otomatik açma anahtarı
        DeclareLaunchArgument(
            name='use_rviz',
            default_value='false',
            description='Launch RViz2 visualization',
        ),
        # Devriye görevi süresi (saniye)
        DeclareLaunchArgument(
            name='duration_sec',
            default_value='30.0',
            description='Patrol maneuver duration in seconds',
        ),
        OpaqueFunction(function=_launch_setup),
    ])
