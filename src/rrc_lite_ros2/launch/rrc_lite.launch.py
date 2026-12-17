"""
rrc_lite.launch.py
Lanza el driver de la placa Huaner/Hiwonder STM32 (RRC Lite).
Publica: /odom_raw, /imu/data_raw, /battery_voltage, TF odom→base_footprint

Argumento drive: '4wd' (por defecto, skid-steer) o '2wd' (diferencial con las
dos ruedas traseras motrices; añade config/rrc_lite_2wd.yaml sobre el base).
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from rrc_lite_ros2.drive_profile import check_drive


def _lanzar_nodo(context, *args, **kwargs):
    drive = check_drive(LaunchConfiguration('drive').perform(context))
    share = get_package_share_directory('rrc_lite_ros2')
    parametros = [os.path.join(share, 'config', 'rrc_lite_params.yaml')]
    if drive == '2wd':
        parametros.append(os.path.join(share, 'config', 'rrc_lite_2wd.yaml'))
    return [Node(
        package='rrc_lite_ros2',
        executable='rrc_lite_node',
        name='rrc_lite_node',
        output='screen',
        parameters=parametros,
        # Remap si quieres cambiar nombres de topics
        # remappings=[('/cmd_vel', '/robot/cmd_vel')],
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'drive', default_value='4wd', choices=['4wd', '2wd'],
            description='Traccion: 4wd (skid-steer) o 2wd (2 ruedas traseras + rueda loca)'),
        OpaqueFunction(function=_lanzar_nodo),
    ])
