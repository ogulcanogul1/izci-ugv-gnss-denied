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
    odom_source = LaunchConfiguration('odom_source').perform(context).lower()
    use_rviz = LaunchConfiguration('use_rviz').perform(context).lower() == 'true'

    # Kapalı döngü karar kaynağını seç: EKF (/odometry/filtered) veya Noisy (/izci/odom_noisy)
    odom_topic = '/odometry/filtered' if odom_source == 'ekf' else '/izci/odom_noisy'

    bringup_share = get_package_share_directory('izci_bringup')
    ctrl_share = get_package_share_directory('izci_controller')
    loc_share = get_package_share_directory('izci_localization')
    desc_share = get_package_share_directory('izci_description')
    world_path = os.path.join(desc_share, 'worlds', 'mission_course.sdf')

    actions = [
        # 1) Kombine Sınav Parkuru (Asfalt -> Çamur -> Çakıl -> 4 Kapı)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(bringup_share, 'launch', 'sim.launch.py')
            ),
            launch_arguments={
                'world': world_path,
                'terrain_mu': '0.50',
            }.items(),
        ),
        # 2) ros2_control + C++ DifferentialController + NoisyOdometryNode
        TimerAction(
            period=3.0,
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        os.path.join(ctrl_share, 'launch', 'controller.launch.py')
                    ),
                    launch_arguments={
                        'use_custom_controller': 'true',
                        'use_sim_time': 'true',
                        'publish_tf': 'false',
                    }.items(),
                ),
                Node(
                    package='izci_controller',
                    executable='noisy_odometry_node',
                    name='noisy_odometry_node',
                    parameters=[{
                        'use_sim_time': True,
                        'slip_noise_std': 0.025,
                    }],
                    output='screen',
                ),
            ],
        ),
        # 3) Lokalizasyon (IMU republisher + 1B Kalman + 15-durumlu EKF)
        TimerAction(
            period=4.0,
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        os.path.join(loc_share, 'launch', 'localization.launch.py')
                    ),
                    launch_arguments={'use_sim_time': 'true'}.items(),
                ),
            ],
        ),
        # 4) Değerlendirici + Kapalı Döngü Pure Pursuit Rota Takipçisi
        TimerAction(
            period=6.0,
            actions=[
                Node(
                    package='izci_mission_eval',
                    executable='gnss_denied_evaluator',
                    name='gnss_denied_evaluator',
                    parameters=[{'use_sim_time': True}],
                    output='screen',
                ),
                Node(
                    package='izci_mission_eval',
                    executable='pure_pursuit_follower',
                    name='pure_pursuit_follower',
                    parameters=[{
                        'use_sim_time': True,
                        'odom_topic': odom_topic,
                    }],
                    output='screen',
                ),
            ],
        ),
    ]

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
        # Kapalı döngü karar kaynağı: 'ekf' (/odometry/filtered) veya 'noisy' (/izci/odom_noisy)
        DeclareLaunchArgument(
            name='odom_source',
            default_value='ekf',
            description='Closed-loop feedback source: ekf or noisy',
        ),
        DeclareLaunchArgument(
            name='use_rviz',
            default_value='false',
            description='Launch RViz2 visualization',
        ),
        OpaqueFunction(function=_launch_setup),
    ])
