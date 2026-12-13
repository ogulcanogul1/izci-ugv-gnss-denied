import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, LoadComposableNodes, Node
from launch_ros.descriptions import ComposableNode, ParameterFile
from nav2_common.launch import RewrittenYaml


def _launch_setup(context, *args, **kwargs):
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'
    use_composition = LaunchConfiguration('use_composition').perform(context).lower() == 'true'
    autostart = LaunchConfiguration('autostart').perform(context).lower() == 'true'
    planner_choice = LaunchConfiguration('planner').perform(context).lower()
    controller_choice = LaunchConfiguration('controller').perform(context).lower()
    params_file = LaunchConfiguration('params_file').perform(context)
    bt_xml_path = LaunchConfiguration('bt_xml').perform(context)

    # Seçilen planlayıcı ve kontrolcü profiline göre BT XML profilini eşle
    planner_id_map = {
        'izci_astar': 'GridBased',
        'izci_dijkstra': 'GridBased',
        'smac2d': 'Smac2D',
    }
    controller_id_map = {
        'izci_rpp': 'FollowPath',
        'nav2_rpp': 'Nav2RPP',
        'mppi': 'MPPI',
    }
    selected_planner_id = planner_id_map.get(planner_choice, 'GridBased')
    selected_controller_id = controller_id_map.get(controller_choice, 'FollowPath')

    effective_bt_xml = bt_xml_path
    if selected_planner_id != 'GridBased' or selected_controller_id != 'FollowPath':
        with open(bt_xml_path, 'r', encoding='utf-8') as f:
            xml_content = f.read()
        xml_content = xml_content.replace(
            'planner_id="GridBased"', f'planner_id="{selected_planner_id}"'
        ).replace(
            'controller_id="FollowPath"', f'controller_id="{selected_controller_id}"'
        )
        tmp_bt = tempfile.NamedTemporaryFile(
            mode='w', suffix='.xml', prefix='izci_bt_', delete=False, encoding='utf-8'
        )
        tmp_bt.write(xml_content)
        tmp_bt.close()
        effective_bt_xml = tmp_bt.name

    param_substitutions = {
        'use_sim_time': str(use_sim_time).lower(),
        'default_nav_to_pose_bt_xml': effective_bt_xml,
    }
    if planner_choice == 'izci_dijkstra':
        param_substitutions['algorithm'] = 'dijkstra'

    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=params_file,
            root_key='',
            param_rewrites=param_substitutions,
            convert_types=True,
        ),
        allow_substs=True,
    )

    lifecycle_nodes = [
        'controller_server',
        'smoother_server',
        'planner_server',
        'behavior_server',
        'bt_navigator',
        'waypoint_follower',
        'velocity_smoother',
    ]

    if use_composition:
        container = ComposableNodeContainer(
            name='nav2_container',
            namespace='',
            package='rclcpp_components',
            executable='component_container_isolated',
            parameters=[configured_params],
            output='screen',
        )

        load_nodes = LoadComposableNodes(
            target_container='nav2_container',
            composable_node_descriptions=[
                ComposableNode(
                    package='nav2_controller',
                    plugin='nav2_controller::ControllerServer',
                    name='controller_server',
                    parameters=[configured_params],
                    remappings=[('cmd_vel', '/cmd_vel_nav_raw')],
                ),
                ComposableNode(
                    package='nav2_smoother',
                    plugin='nav2_smoother::SmootherServer',
                    name='smoother_server',
                    parameters=[configured_params],
                ),
                ComposableNode(
                    package='nav2_planner',
                    plugin='nav2_planner::PlannerServer',
                    name='planner_server',
                    parameters=[configured_params],
                ),
                ComposableNode(
                    package='nav2_behaviors',
                    plugin='behavior_server::BehaviorServer',
                    name='behavior_server',
                    parameters=[configured_params],
                    remappings=[('cmd_vel', '/cmd_vel_nav')],
                ),
                ComposableNode(
                    package='nav2_bt_navigator',
                    plugin='nav2_bt_navigator::BtNavigator',
                    name='bt_navigator',
                    parameters=[configured_params],
                ),
                ComposableNode(
                    package='nav2_waypoint_follower',
                    plugin='nav2_waypoint_follower::WaypointFollower',
                    name='waypoint_follower',
                    parameters=[configured_params],
                ),
                ComposableNode(
                    package='nav2_velocity_smoother',
                    plugin='nav2_velocity_smoother::VelocitySmoother',
                    name='velocity_smoother',
                    parameters=[configured_params],
                    remappings=[
                        ('cmd_vel', '/cmd_vel_nav_raw'),
                        ('cmd_vel_smoothed', '/cmd_vel_nav'),
                    ],
                ),
                ComposableNode(
                    package='nav2_lifecycle_manager',
                    plugin='nav2_lifecycle_manager::LifecycleManager',
                    name='lifecycle_manager_navigation',
                    parameters=[{
                        'use_sim_time': use_sim_time,
                        'autostart': autostart,
                        'node_names': lifecycle_nodes,
                        'bond_timeout': 4.0,
                        'attempt_respawn_reconnection': True,
                    }],
                ),
            ],
        )
        return [container, load_nodes]

    return [
        Node(
            package='nav2_controller',
            executable='controller_server',
            name='controller_server',
            parameters=[configured_params],
            remappings=[('cmd_vel', '/cmd_vel_nav_raw')],
            output='screen',
        ),
        Node(
            package='nav2_smoother',
            executable='smoother_server',
            name='smoother_server',
            parameters=[configured_params],
            output='screen',
        ),
        Node(
            package='nav2_planner',
            executable='planner_server',
            name='planner_server',
            parameters=[configured_params],
            output='screen',
        ),
        Node(
            package='nav2_behaviors',
            executable='behavior_server',
            name='behavior_server',
            parameters=[configured_params],
            remappings=[('cmd_vel', '/cmd_vel_nav')],
            output='screen',
        ),
        Node(
            package='nav2_bt_navigator',
            executable='bt_navigator',
            name='bt_navigator',
            parameters=[configured_params],
            output='screen',
        ),
        Node(
            package='nav2_waypoint_follower',
            executable='waypoint_follower',
            name='waypoint_follower',
            parameters=[configured_params],
            output='screen',
        ),
        Node(
            package='nav2_velocity_smoother',
            executable='velocity_smoother',
            name='velocity_smoother',
            parameters=[configured_params],
            remappings=[
                ('cmd_vel', '/cmd_vel_nav_raw'),
                ('cmd_vel_smoothed', '/cmd_vel_nav'),
            ],
            output='screen',
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            parameters=[{
                'use_sim_time': use_sim_time,
                'autostart': autostart,
                'node_names': lifecycle_nodes,
                'bond_timeout': 4.0,
                'attempt_respawn_reconnection': True,
            }],
            output='screen',
        ),
    ]


def generate_launch_description():
    """Tek-konteyner (use_composition:=true) veya çoklu-süreç Nav2 yığını başlatıcısı."""
    nav_share = get_package_share_directory('izci_navigation')
    default_params = os.path.join(nav_share, 'config', 'nav2_params.yaml')
    default_bt = os.path.join(nav_share, 'behavior_trees', 'izci_tactical_recon_bt.xml')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('use_composition', default_value='true'),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument('planner', default_value='izci_astar'),
        DeclareLaunchArgument('controller', default_value='izci_rpp'),
        DeclareLaunchArgument('params_file', default_value=default_params),
        DeclareLaunchArgument('bt_xml', default_value=default_bt),
        OpaqueFunction(function=_launch_setup),
    ])
