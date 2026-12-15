#!/usr/bin/env python3
"""
teleop.launch.py — Teleop con mando 8BitDo Ultimate 2C

Lanza joy_linux_node + teleop_twist_joy para controlar el robot manualmente.
Se usa joy_linux (lee /dev/input/js0) igual que el modo mapeo: se reconecta
solo si el dongle se cae o el mando se duerme (el joy_node SDL antiguo se
quedaba zombi tras reconectar el dongle). Con respawn por si muere.
El mando 8BitDo va por el dongle 2.4G (XInput); el Bluetooth ya no se usa.

Uso:
  ros2 launch robotica_bringup teleop.launch.py
  ros2 launch robotica_bringup teleop.launch.py dev:=/dev/input/js1

Emparejamiento previo (una sola vez):
  bluetoothctl
    power on
    agent on
    default-agent
    scan on
    pair   <MAC>
    trust  <MAC>
    connect <MAC>
    quit

Modo del mando: Android (Start+B al encender hasta que el LED parpadee rápido).
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    cfg = os.path.join(
        get_package_share_directory('robotica_bringup'),
        'config', '8bitdo_teleop.yaml'
    )

    dev_arg = DeclareLaunchArgument(
        'dev', default_value='/dev/input/js0',
        description='Dispositivo joystick (joydev) que lee joy_linux')

    dev = LaunchConfiguration('dev')

    # Misma configuracion que mapping.launch.py (mapeo de ejes/botones identico
    # al del joy SDL: RB=btn5, avance=eje1, giro=eje3).
    joy_node = Node(
        package='joy_linux',
        executable='joy_linux_node',
        name='joy_node',
        output='screen',
        parameters=[cfg, {'dev': dev}],
        respawn=True,
        respawn_delay=1.0,
    )

    teleop_node = Node(
        package='teleop_twist_joy',
        executable='teleop_node',
        name='teleop_twist_joy_node',
        output='screen',
        parameters=[cfg],
        remappings=[
            # TwistStamped → /cmd_vel/teleop → twist_mux (prioridad 10)
            ('/cmd_vel', '/cmd_vel/teleop'),
        ],
    )

    return LaunchDescription([
        dev_arg,
        joy_node,
        teleop_node,
    ])
