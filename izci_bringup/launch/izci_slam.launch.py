import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _launch_setup(context, *args, **kwargs):
    world_path = LaunchConfiguration('world').perform(context)
    use_custom = LaunchConfiguration('use_custom_controller').perform(context).lower() == 'true'
    inject_noise = LaunchConfiguration('inject_odom_noise').perform(context).lower() == 'true'
    use_rviz = LaunchConfiguration('use_rviz').perform(context).lower() == 'true'

    desc_share = get_package_share_directory('izci_description')
    bringup_share = get_package_share_directory('izci_bringup')
    ctrl_share = get_package_share_directory('izci_controller')
    loc_share = get_package_share_directory('izci_localization')
    mapping_share = get_package_share_directory('izci_mapping')
    nav_share = get_package_share_directory('izci_navigation')
    ros_gz_sim_share = get_package_share_directory('ros_gz_sim')

    model_path = os.path.join(desc_share, 'urdf', 'izci.urdf.xacro')
    bridge_config = os.path.join(bringup_share, 'config', 'gz_bridge.yaml')
    rviz_config = os.path.join(desc_share, 'rviz', 'slam_mapping_lab.rviz')
    twist_mux_topics = os.path.join(ctrl_share, 'config', 'twist_mux_topics.yaml')
    twist_mux_locks = os.path.join(ctrl_share, 'config', 'twist_mux_locks.yaml')

    robot_description = ParameterValue(
        Command([
            'xacro ', model_path,
            ' is_sim:=true',
            ' terrain_mu:=1.0',
            ' enable_lidar:=true',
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
        launch_arguments={'gz_args': ['-r ', world_path]}.items(),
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
            'config_file': bridge_config,
            'use_sim_time': True,
        }],
        output='screen',
    )

    # Aşama 2: spawn_robot tamamlanınca joint_state_broadcaster başlatılır
    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            '--controller-manager', '/controller_manager',
        ],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    # Aşama 3: joint_state_broadcaster aktif olunca kontrolcü + twist_mux + EKF + SLAM başlar
    post_jsb_actions = []

    if use_custom:
        post_jsb_actions.append(
            Node(
                package='controller_manager',
                executable='spawner',
                arguments=[
                    'simple_velocity_controller',
                    '--controller-manager', '/controller_manager',
                ],
                parameters=[{'use_sim_time': True}],
                output='screen',
            )
        )
        post_jsb_actions.append(
            Node(
                package='izci_controller',
                executable='differential_controller_node',
                name='differential_controller',
                parameters=[{
                    'use_sim_time': True,
                    'publish_tf': False,
                }],
                output='screen',
            )
        )
    else:
        post_jsb_actions.append(
            Node(
                package='controller_manager',
                executable='spawner',
                arguments=[
                    'diff_drive_controller',
                    '--controller-manager', '/controller_manager',
                    '--controller-ros-args',
                    '-r /diff_drive_controller/cmd_vel:=/izci/cmd_vel '
                    '-r /diff_drive_controller/odom:=/izci/odom_wheel',
                ],
                parameters=[{'use_sim_time': True}],
                output='screen',
            )
        )

    post_jsb_actions.append(
        Node(
            package='twist_mux',
            executable='twist_mux',
            name='twist_mux',
            parameters=[
                twist_mux_topics,
                twist_mux_locks,
                {'use_sim_time': True},
            ],
            remappings=[('cmd_vel_out', '/izci/cmd_vel')],
            output='screen',
        )
    )

    if inject_noise:
        post_jsb_actions.append(
            Node(
                package='izci_controller',
                executable='noisy_odometry_node',
                name='noisy_odometry_node',
                parameters=[{'use_sim_time': True}],
                output='screen',
            )
        )
        odom_topic = '/izci/odom_noisy'
    else:
        odom_topic = '/izci/odom_raw' if use_custom else '/izci/odom_wheel'

    post_jsb_actions.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(loc_share, 'launch', 'localization.launch.py')
            ),
            launch_arguments={
                'use_sim_time': 'true',
                'odom_topic': odom_topic,
            }.items(),
        )
    )

    post_jsb_actions.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(nav_share, 'launch', 'safety_monitor.launch.py')
            ),
            launch_arguments={
                'use_sim_time': 'true',
                'autostart': 'true',
            }.items(),
        )
    )

    post_jsb_actions.append(
        Node(
            package='izci_mapping',
            executable='occupancy_grid_mapper_node',
            name='occupancy_grid_mapper',
            parameters=[{
                'use_sim_time': True,
                'map_frame': 'odom',
            }],
            output='screen',
        )
    )

    post_jsb_actions.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(mapping_share, 'launch', 'slam.launch.py')
            ),
            launch_arguments={'use_sim_time': 'true'}.items(),
        )
    )

    if use_rviz:
        rviz_env = dict(os.environ)
        if os.path.exists('/dev/dxg'):
            rviz_env['LIBGL_ALWAYS_SOFTWARE'] = '1'
            rviz_env['QT_X11_NO_MITSHM'] = '1'
        post_jsb_actions.append(
            Node(
                package='rviz2',
                executable='rviz2',
                name='rviz2',
                arguments=['-d', rviz_config],
                parameters=[{'use_sim_time': True}],
                additional_env=rviz_env,
                output='screen',
            )
        )

    on_spawn_exit = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_robot,
            on_exit=[joint_state_broadcaster_spawner],
        )
    )

    on_jsb_exit = RegisterEventHandler(
        OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=post_jsb_actions,
        )
    )

    return [
        gz_resource_path,
        gazebo,
        robot_state_publisher,
        spawn_robot,
        gz_bridge,
        on_spawn_exit,
        on_jsb_exit,
    ]


def generate_launch_description():
    """Olay güdümlü (OnProcessExit) tam İZCİ v2.0 SLAM + EKF + Emniyet Kalkanı başlatıcısı."""
    desc_share = get_package_share_directory('izci_description')
    default_world = os.path.join(desc_share, 'worlds', 'tactical_compound.sdf')

    return LaunchDescription([
        DeclareLaunchArgument(
            name='world',
            default_value=default_world,
            description='Absolute path to Gazebo Harmonic SDF world file',
        ),
        DeclareLaunchArgument(
            name='use_custom_controller',
            default_value='false',
            description='false: production 100 Hz diff_drive_controller, true: custom C++ controller',
        ),
        DeclareLaunchArgument(
            name='inject_odom_noise',
            default_value='false',
            description='false: clean wheel odometry, true: inject artificial slip noise for V&V',
        ),
        DeclareLaunchArgument(
            name='use_rviz',
            default_value='true',
            description='Launch RViz2 with slam_mapping_lab.rviz',
        ),
        OpaqueFunction(function=_launch_setup),
    ])
