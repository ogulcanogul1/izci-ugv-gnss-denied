import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """İZCİ İKA URDF/Xacro modelini RViz2 üzerinde görselleştirmek ve test etmek için launch tanımını oluşturur.

    Bu fonksiyon ROS 2 launch sistemi tarafından otomatik olarak çağrılır ve şu işlemleri sırasıyla kurar:
    1. `model` ve `rviz_config` launch argümanlarını varsayılan paket yollarıyla tanımlar; böylece
       dışarıdan farklı bir Xacro veya RViz profili verilebilir.
    2. `xacro` komutunu çalıştırarak Xacro dosyalarını ham URDF XML metnine derler ve ROS 2 Jazzy'de
       YAML olarak yanlış yorumlanmaması için `ParameterValue(..., value_type=str)` ile sarar.
    3. Üç ana düğümü (node) başlatır:
       - `robot_state_publisher`: URDF'i `/robot_description` topic'inde yayınlar ve sabit/hareketli
         eklemlerin TF dönüşümlerini hesaplar.
       - `joint_state_publisher_gui`: Hareketli eklemleri (sol/sağ tahrik tekerlekleri) arayüzdeki
         sürgülerle manuel olarak döndürüp test etmeyi sağlar.
       - `rviz2`: `model_inspect.rviz` profili ile robot modelini, TF eksenlerini ve zemin ızgarasını açar.

    Returns:
        LaunchDescription: Launch argümanları ve görselleştirme düğümlerini içeren ROS 2 başlatma tanımı.
    """
    pkg_share = get_package_share_directory('izci_description')
    default_model_path = os.path.join(pkg_share, 'urdf', 'izci.urdf.xacro')
    default_rviz_path = os.path.join(pkg_share, 'rviz', 'model_inspect.rviz')

    # model argümanı: Hangi Xacro/URDF dosyasının yükleneceğini dışarıdan değiştirebilmeni sağlar
    model_arg = DeclareLaunchArgument(
        name='model',
        default_value=default_model_path,
        description='Absolute path to robot Xacro/URDF file',
    )

    # rviz_config argümanı: RViz2 açılırken hangi görünüm profilini (.rviz) yükleyeceğini belirler
    rviz_arg = DeclareLaunchArgument(
        name='rviz_config',
        default_value=default_rviz_path,
        description='Absolute path to RViz2 config file',
    )

    # ParameterValue(..., value_type=str): ROS 2 Jazzy'de XML metninin yanlışlıkla YAML sanılmasını engeller
    robot_description = ParameterValue(
        Command(['xacro ', LaunchConfiguration('model')]),
        value_type=str,
    )

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description}],
    )

    joint_state_publisher_gui_node = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
    )

    rviz_env = dict(os.environ)
    if os.path.exists('/dev/dxg'):
        rviz_env['LIBGL_ALWAYS_SOFTWARE'] = '1'
        rviz_env['QT_X11_NO_MITSHM'] = '1'

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', LaunchConfiguration('rviz_config')],
        additional_env=rviz_env,
    )

    return LaunchDescription([
        model_arg,
        rviz_arg,
        robot_state_publisher_node,
        joint_state_publisher_gui_node,
        rviz_node,
    ])
