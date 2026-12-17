#!/usr/bin/env python3
"""
mapping.launch.py - MODO MAPEO (Opcion 2)

SLAM Toolbox + base motriz (rrc_lite) + LIDAR + teleop (mando 8BitDo) + Foxglove.
SIN Nav2 (que satura el Pi 2GB): asi SLAM tiene CPU para construir el mapa.

Uso:
  1) Parar el bringup completo:   sudo systemctl stop robot-bringup.service
  2) ros2 launch robotica_bringup mapping.launch.py
  3) Conducir con el mando (manten RB pulsado) para recorrer la zona.
  4) Guardar el mapa:
       mkdir -p /home/mimavi/maps
       ros2 run nav2_map_server map_saver_cli -f /home/mimavi/maps/casa

Odometria: la publica rrc_lite_node (odom->base_footprint). Sin EKF para
mantenerlo ligero; si el mapa sale distorsionado en los giros, anadir EKF/IMU.
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from rrc_lite_ros2.drive_profile import base_link_x


def _base_footprint_tf(context, *args, **kwargs):
    """base_footprint -> base_link; en 2WD base_link queda delante del eje trasero."""
    x = base_link_x(LaunchConfiguration('drive').perform(context))
    return [Node(
        package='tf2_ros', executable='static_transform_publisher',
        name='base_footprint_to_base_link',
        arguments=[('%g' % x), '0', '0', '0', '0', '0', 'base_footprint', 'base_link'])]


def generate_launch_description():
    bringup_dir = get_package_share_directory('robotica_bringup')
    rrc_dir     = get_package_share_directory('rrc_lite_ros2')
    lidar_dir   = get_package_share_directory('m1ct_d2')
    slam_dir    = get_package_share_directory('slam_toolbox')

    cfg       = os.path.join(bringup_dir, 'config')
    slam_yaml = os.path.join(cfg, 'slam_toolbox.yaml')
    joy_yaml  = os.path.join(cfg, '8bitdo_teleop.yaml')
    ekf_yaml  = os.path.join(cfg, 'ekf.yaml')

    # 1. Motores: recibe /cmd_vel (TwistStamped), publica odom->base_footprint
    drive_arg = DeclareLaunchArgument(
        'drive', default_value='4wd', choices=['4wd', '2wd'],
        description='Traccion: 4wd (skid-steer) o 2wd (2 ruedas traseras + rueda loca)')
    rrc_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(rrc_dir, 'launch', 'rrc_lite.launch.py')),
        launch_arguments={'drive': LaunchConfiguration('drive')}.items())

    # 2. LIDAR (publica /scan)
    #    lidar_deskew:=true -> el driver sella cada vuelta en su inicio y
    #    publica /scan_raw; lidar_deskew la corrige con el giroscopio y publica
    #    /scan con la geometria de siempre y el sello del centro de la vuelta
    #    (retardo medido en el carton: ~65 ms; con deskew queda en +6..+24 ms
    #    y 0,5 grados de error; ver docs/COORDINACION.md). Activo por defecto;
    #    lidar_deskew:=false vuelve al driver en modo normal.
    deskew = LaunchConfiguration('lidar_deskew')
    deskew_arg = DeclareLaunchArgument(
        'lidar_deskew', default_value='true',
        description='true: driver con sello de adquisicion + lidar_deskew -> /scan')
    lidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(lidar_dir, 'launch', 'lidar.launch.py')),
        launch_arguments={
            'port': '/dev/sc_mini',
            'acquisition_timing': deskew,
            'scan_topic': PythonExpression(
                ["'/scan_raw' if '", deskew, "'.lower() == 'true' else '/scan'"]),
        }.items())
    deskew_node = Node(
        package='robotica_bringup', executable='lidar_deskew',
        name='lidar_deskew', output='screen',
        condition=IfCondition(deskew),
        parameters=[{'enabled': True, 'input_timing': 'first_ray'}],
        remappings=[('/scan', '/scan_raw'), ('/scan_deskew', '/scan')])

    # 2b. Pausa del LIDAR: corta sus barridos (/lidar_status) sin actividad; el motor sigue girando
    lidar_reposo_arg = DeclareLaunchArgument(
        'lidar_reposo', default_value='true',
        description='true: lanza el nodo que pausa los barridos del LIDAR sin actividad (no ahorra batería; plazo 0 = nunca)')
    lidar_reposo_s_arg = DeclareLaunchArgument(
        'lidar_reposo_s', default_value='0',
        description='Segundos sin actividad antes de apagar el LIDAR (0 = nunca apagarlo)')
    lidar_vigilante_arg = DeclareLaunchArgument(
        'lidar_vigilante', default_value='true',
        description='true: reinicia el driver del LIDAR si el USB se desconecta y reconecta')
    lidar_vigilante_node = Node(
        package='robotica_bringup', executable='lidar_vigilante',
        name='lidar_vigilante', output='screen',
        condition=IfCondition(LaunchConfiguration('lidar_vigilante')))

    lidar_reposo_node = Node(
        package='robotica_bringup', executable='lidar_reposo',
        name='lidar_reposo', output='screen',
        condition=IfCondition(LaunchConfiguration('lidar_reposo')),
        parameters=[{'idle_timeout_s': ParameterValue(
            LaunchConfiguration('lidar_reposo_s'), value_type=float)}])

    # 3. Teleop: joy_node + teleop_twist_joy -> /cmd_vel DIRECTO
    #    (sin twist_mux; en mapeo no hay Nav2 ni collision_monitor)
    joy_node = Node(
        package='joy_linux', executable='joy_linux_node', name='joy_node',
        output='screen', parameters=[joy_yaml, {'dev': '/dev/input/js0'}],
        respawn=True, respawn_delay=1.0)  # joy_linux se reconecta solo (el joy SDL queda zombi)
    teleop_node = Node(
        package='teleop_twist_joy', executable='teleop_node',
        name='teleop_twist_joy_node', output='screen',
        parameters=[joy_yaml])   # publica TwistStamped en /cmd_vel por defecto

    # 4. TFs estaticos (base_footprint -> base_link -> laser_link)
    base_laser_tf = Node(
        package='tf2_ros', executable='static_transform_publisher',
        name='base_link_to_laser_link',
        arguments=['0', '0', '0.18', '1.5708', '0', '0', 'base_link', 'laser_link'])
    base_footprint_tf = OpaqueFunction(function=_base_footprint_tf)
    # IMU en base_link (Z vertical, identidad sirve para el yaw del giroscopio)
    base_imu_tf = Node(
        package='tf2_ros', executable='static_transform_publisher',
        name='base_link_to_imu_link',
        arguments=['0', '0', '0', '0', '0', '0', 'base_link', 'imu_link'])

    # 5. SLAM Toolbox (mode: mapping en el yaml)
    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(slam_dir, 'launch', 'online_sync_launch.py')),
        launch_arguments={'slam_params_file': slam_yaml}.items())

    # 6. EKF: fusiona /odom_raw + IMU (giroscopio) -> TF odom->base_footprint
    #    con giro fiable. rrc_lite_node tiene publish_odom_tf=false para no chocar.
    ekf_node = Node(
        package='robot_localization', executable='ekf_node',
        name='ekf_filter_node', output='screen',
        parameters=[ekf_yaml],
        remappings=[('odometry/filtered', '/odom')])

    # 7. Foxglove (para ver el mapa en construccion)
    foxglove_bridge = Node(
        package='foxglove_bridge', executable='foxglove_bridge',
        name='foxglove_bridge', output='screen',
        parameters=[{'port': 8765, 'address': '0.0.0.0', 'tls': False,
                     'topic_whitelist': ['.*'], 'max_qos_depth': 10,
                     'num_threads': 2, 'send_buffer_limit': 10000000}])

    return LaunchDescription([
        deskew_arg, drive_arg,
        lidar_reposo_arg, lidar_reposo_s_arg, lidar_vigilante_arg,
        rrc_launch, lidar_launch, deskew_node, lidar_reposo_node, lidar_vigilante_node,
        joy_node, teleop_node,
        base_laser_tf, base_footprint_tf, base_imu_tf,
        ekf_node, slam_launch, foxglove_bridge,
    ])
