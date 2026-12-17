#!/usr/bin/env python3
"""
lidar.launch.py — Driver COIN-D6 (Guoke Optoelectronics / CSPC m1ct_d2)

Lanza el nodo m1ct_d2 que publica sensor_msgs/LaserScan en /scan.

Requisitos previos en la Pi:
  sudo cp sc_mini.rules /etc/udev/rules.d/
  sudo udevadm control --reload-rules && sudo udevadm trigger

Uso:
  ros2 launch m1ct_d2 lidar.launch.py
  ros2 launch m1ct_d2 lidar.launch.py port:=/dev/ttyUSB0
  ros2 launch m1ct_d2 lidar.launch.py acquisition_timing:=true scan_topic:=/scan_raw
    (sello al inicio de la vuelta, orden horario: solo para lidar_deskew)
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():

    pkg_dir = get_package_share_directory('m1ct_d2')
    params_file = os.path.join(pkg_dir, 'params', 'm1ct_d2.yaml')

    port_arg = DeclareLaunchArgument(
        'port', default_value='/dev/sc_mini',
        description='Puerto serial del LIDAR (p.ej. /dev/ttyUSB0 o /dev/sc_mini)')

    timing_arg = DeclareLaunchArgument(
        'acquisition_timing', default_value='false',
        description='true: sello del inicio de vuelta y rayos en orden temporal '
                    '(geometria distinta: consumir solo a traves de lidar_deskew)')
    topic_arg = DeclareLaunchArgument(
        'scan_topic', default_value='/scan',
        description='Topico donde publica el driver')

    lidar_node = Node(
        package='m1ct_d2',
        executable='m1ct_d2',
        name='m1ct_d2_node',
        output='screen',
        parameters=[params_file, {
            'port': LaunchConfiguration('port'),
            'acquisition_timing': ParameterValue(
                LaunchConfiguration('acquisition_timing'), value_type=bool),
        }],
        remappings=[
            ('scan', LaunchConfiguration('scan_topic')),
        ],
        # El driver abre el puerto una sola vez: si el USB se desconecta se queda
        # con el descriptor muerto. lidar_vigilante lo mata y este respawn lo relanza.
        respawn=True,
        respawn_delay=3.0,
    )

    return LaunchDescription([
        port_arg,
        timing_arg,
        topic_arg,
        lidar_node,
    ])
