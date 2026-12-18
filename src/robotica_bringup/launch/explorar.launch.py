#!/usr/bin/env python3
"""
explorar.launch.py - MODO EXPLORAR (fase D1 del plan de exploración)

SLAM (slam_toolbox) + Nav2 ligero (config/nav2_explorar.yaml) + explorador por fronteras,
a la vez. El SLAM es la única fuente de /map y de la TF map->odom (sin AMCL ni map_server).

De momento SOLO EN SIMULACIÓN: el simulador diferencial (sim_diferencial) sustituye a la
base, al LIDAR y al EKF, y todo corre en el dominio aislado 77. El modo real (sim:=false)
queda bloqueado hasta las pruebas supervisadas con Víctor (fases C3 y D4).

Uso (en el dominio 77):
  ros2 launch robotica_bringup explorar.launch.py
  ros2 launch robotica_bringup explorar.launch.py mundo:=/ruta/mundo.yaml autoarranque:=true
Luego:
  ros2 service call /explorador/iniciar std_srvs/srv/Trigger
  ros2 topic echo /explorador/estado
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, LogInfo, OpaqueFunction,
                            RegisterEventHandler)
from launch.conditions import IfCondition
from launch.events import matches_action
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue

from rrc_lite_ros2.drive_profile import base_link_x

# Nodos de Nav2 que se lanzan (paquete, ejecutable, plugin de componente).
NAV2_NODOS = [
    ('nav2_controller', 'controller_server', 'nav2_controller::ControllerServer'),
    ('nav2_planner', 'planner_server', 'nav2_planner::PlannerServer'),
    ('nav2_behaviors', 'behavior_server', 'behavior_server::BehaviorServer'),
    ('nav2_bt_navigator', 'bt_navigator', 'nav2_bt_navigator::BtNavigator'),
    ('nav2_velocity_smoother', 'velocity_smoother',
     'nav2_velocity_smoother::VelocitySmoother'),
    ('nav2_collision_monitor', 'collision_monitor',
     'nav2_collision_monitor::CollisionMonitor'),
]

# Remapeos de la cadena de velocidades (ver la cabecera de nav2_explorar.yaml).
NAV2_REMAPEOS = {
    'controller_server': [('cmd_vel', 'cmd_vel_nav')],
    'behavior_server': [('cmd_vel', 'cmd_vel_nav')],
    'velocity_smoother': [('cmd_vel', 'cmd_vel_nav')],
}


def _comprobar_entorno(context, *args, **kwargs):
    if LaunchConfiguration('sim').perform(context).lower() not in ('true', '1'):
        raise RuntimeError(
            'explorar.launch.py: el modo real (sim:=false) aún no está habilitado; '
            'se hará en las pruebas supervisadas con Víctor (fases C3 y D4).')
    if (os.environ.get('ROS_DOMAIN_ID') != '77'
            or os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST'):
        raise RuntimeError('explorar.launch.py en simulación requiere ROS_DOMAIN_ID=77 y '
                           'ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST')
    return []


def _simulacion_y_tf(context, *args, **kwargs):
    """Simulador y TF estáticas con la misma geometría que el robot real."""
    x = base_link_x(LaunchConfiguration('drive').perform(context))
    sim = Node(
        package='robotica_bringup', executable='sim_diferencial', name='sim_diferencial',
        output='screen',
        parameters=[{
            'mundo': LaunchConfiguration('mundo').perform(context),
            'laser_x': float(x),
            'laser_yaw': 1.5708,
            'semilla': int(LaunchConfiguration('semilla').perform(context)),
        }])
    base_tf = Node(
        package='tf2_ros', executable='static_transform_publisher',
        name='base_footprint_to_base_link',
        arguments=['--x', '%g' % x, '--frame-id', 'base_footprint',
                   '--child-frame-id', 'base_link'])
    laser_tf = Node(
        package='tf2_ros', executable='static_transform_publisher',
        name='base_link_to_laser_link',
        arguments=['--z', '0.18', '--yaw', '1.5708', '--frame-id', 'base_link',
                   '--child-frame-id', 'laser_link'])
    return [sim, base_tf, laser_tf]


def _keepout(context, *args, **kwargs):
    mask = LaunchConfiguration('keepout_mask').perform(context).strip()
    if not mask:
        return []
    _comprobar_entorno(context)
    if not os.path.isabs(mask) or not os.path.isfile(mask):
        raise RuntimeError('keepout_mask debe ser una ruta absoluta a un YAML existente')
    return [
        Node(package='nav2_map_server', executable='map_server', name='keepout_mask_server',
             output='screen', parameters=[{'yaml_filename': mask,
                 'frame_id': 'map'}],
             remappings=[('map', '/keepout_filter_mask')]),
        Node(package='nav2_map_server', executable='costmap_filter_info_server',
             name='keepout_info_server', output='screen',
             parameters=[{'type': 0, 'filter_info_topic': '/keepout_filter_info',
                          'mask_topic': '/keepout_filter_mask', 'base': 0.0,
                          'multiplier': 1.0}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_keepout', output='screen',
             parameters=[{'autostart': True, 'node_names':
                          ['keepout_mask_server', 'keepout_info_server']}]),
    ]


def _nav2(context, *args, **kwargs):
    params = LaunchConfiguration('nav2_params').perform(context)
    mask = LaunchConfiguration('keepout_mask').perform(context).strip()
    param_files = [params]
    if mask:
        cfg = os.path.join(get_package_share_directory('robotica_bringup'), 'config')
        param_files.append(os.path.join(cfg, 'keepout_sim.yaml'))
    nombres = [n for _, n, _ in NAV2_NODOS]
    gestor = {'autostart': True, 'bond_timeout': 4.0, 'node_names': nombres}
    if LaunchConfiguration('composicion').perform(context).lower() in ('true', '1'):
        # Un solo proceso para todo Nav2: ahorra mucha RAM en la Pi de 2 GB.
        componentes = [
            ComposableNode(package=pkg, plugin=plugin, name=name, parameters=param_files,
                           remappings=NAV2_REMAPEOS.get(name, []))
            for pkg, name, plugin in NAV2_NODOS]
        componentes.append(ComposableNode(
            package='nav2_lifecycle_manager', plugin='nav2_lifecycle_manager::LifecycleManager',
            name='lifecycle_manager_navigation', parameters=[gestor]))
        # El fichero de parámetros también va al contenedor (como hace nav2_bringup): a los
        # componentes launch_ros solo les pasa los parámetros de su propio nombre, y sin esto
        # los subnodos local_costmap/global_costmap se quedan con la configuración por defecto.
        return [ComposableNodeContainer(
            name='nav2_container', namespace='', package='rclcpp_components',
            executable='component_container_isolated', output='screen',
            parameters=param_files,
            composable_node_descriptions=componentes)]
    nodos = [Node(package=pkg, executable=name, name=name, output='screen',
                  parameters=param_files, remappings=NAV2_REMAPEOS.get(name, []))
             for pkg, name, _ in NAV2_NODOS]
    nodos.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                      name='lifecycle_manager_navigation', output='screen',
                      parameters=[gestor]))
    return nodos


def _slam(context, *args, **kwargs):
    """slam_toolbox como en su online_*_launch.py (nodo de ciclo de vida que se configura y
    activa solo), pero con la TF map->odom a 20 Hz en vez de 50: cada mensaje de /tf lo
    deserializan todos los nodos que escuchan TF, y en la Pi eso cuesta CPU."""
    modo = LaunchConfiguration('slam_modo').perform(context)
    if modo not in ('async', 'sync'):
        raise RuntimeError("slam_modo debe ser 'async' o 'sync'")
    periodo = float(LaunchConfiguration('slam_tf_periodo').perform(context))
    extra = {'use_lifecycle_manager': False, 'use_sim_time': False,
             'transform_publish_period': periodo,
             # Sello de map->odom = último scan + esto. Con el grafo grande el SLAM
             # tarda en procesar y la TF se quedaba vieja: Nav2 abortaba las metas.
             'transform_timeout': 0.5}
    grafo = LaunchConfiguration('slam_grafo').perform(context).strip()
    if grafo:
        # Retomar un grafo guardado (ruta sin extensión) con el robot en esa pose del mapa.
        try:
            pose = [float(v) for v in
                    LaunchConfiguration('slam_pose_grafo').perform(context).split(',')]
        except ValueError:
            pose = []
        if len(pose) != 3:
            raise RuntimeError("slam_pose_grafo debe ser 'x,y,yaw' (m, m, rad)")
        extra['map_file_name'] = grafo
        extra['map_start_pose'] = pose
    slam = LifecycleNode(
        package='slam_toolbox', executable='%s_slam_toolbox_node' % modo,
        name='slam_toolbox', namespace='', output='screen',
        parameters=[LaunchConfiguration('slam_params').perform(context), extra])
    configurar = EmitEvent(event=ChangeState(
        lifecycle_node_matcher=matches_action(slam),
        transition_id=Transition.TRANSITION_CONFIGURE))
    activar = RegisterEventHandler(OnStateTransition(
        target_lifecycle_node=slam, start_state='configuring', goal_state='inactive',
        entities=[LogInfo(msg='[explorar] activando slam_toolbox'),
                  EmitEvent(event=ChangeState(
                      lifecycle_node_matcher=matches_action(slam),
                      transition_id=Transition.TRANSITION_ACTIVATE))]))
    return [slam, configurar, activar]


def generate_launch_description():
    bringup_dir = get_package_share_directory('robotica_bringup')
    cfg = os.path.join(bringup_dir, 'config')

    args = [
        DeclareLaunchArgument('sim', default_value='true',
                              description='true: simulación en el dominio 77 (único modo por ahora)'),
        DeclareLaunchArgument('mundo',
                              default_value=os.path.join(cfg, 'mundos', 'piso_inventado.yaml'),
                              description='Mundo del simulador (YAML de segmentos o de mapa)'),
        DeclareLaunchArgument('semilla', default_value='7',
                              description='Semilla del ruido del simulador'),
        DeclareLaunchArgument('drive', default_value='2wd', choices=['4wd', '2wd'],
                              description='Geometría de la base (posición del LIDAR)'),
        DeclareLaunchArgument('composicion', default_value='true',
                              description='true: Nav2 en un solo proceso (menos RAM)'),
        DeclareLaunchArgument('slam_modo', default_value='async', choices=['async', 'sync'],
                              description='slam_toolbox asíncrono (descarta scans si va justo) o síncrono'),
        DeclareLaunchArgument('slam_params', default_value=os.path.join(cfg, 'slam_toolbox.yaml')),
        DeclareLaunchArgument('slam_grafo', default_value='',
                              description='Grafo de slam_toolbox a retomar (ruta sin extensión)'),
        DeclareLaunchArgument('slam_pose_grafo', default_value='0,0,0',
                              description="Pose del robot en el mapa retomado: 'x,y,yaw'"),
        DeclareLaunchArgument('slam_tf_periodo', default_value='0.05',
                              description='Periodo (s) de la TF map->odom del SLAM (mapeo usa 0,02)'),
        DeclareLaunchArgument('keepout_mask', default_value='',
                              description='YAML absoluto de máscara sintética; vacío desactiva keepout'),
        DeclareLaunchArgument('nav2_params', default_value=os.path.join(cfg, 'nav2_explorar.yaml')),
        DeclareLaunchArgument('explorador', default_value='true',
                              description='true: lanza el nodo explorador'),
        DeclareLaunchArgument('autoarranque', default_value='false',
                              description='true: el explorador empieza solo al estar listo'),
        DeclareLaunchArgument('tiempo_max_s', default_value='900.0',
                              description='Tiempo máximo de exploración antes de volver'),
    ]

    twist_mux = Node(
        package='twist_mux', executable='twist_mux', name='twist_mux', output='screen',
        parameters=[os.path.join(cfg, 'twist_mux.yaml')],
        remappings=[('cmd_vel_out', '/cmd_vel')])

    explorador = Node(
        package='robotica_bringup', executable='explorador', name='explorador',
        output='screen', condition=IfCondition(LaunchConfiguration('explorador')),
        parameters=[{
            'autoarranque': ParameterValue(LaunchConfiguration('autoarranque'), value_type=bool),
            'tiempo_max_s': ParameterValue(LaunchConfiguration('tiempo_max_s'), value_type=float),
        }])

    return LaunchDescription(args + [
        OpaqueFunction(function=_comprobar_entorno),
        OpaqueFunction(function=_simulacion_y_tf),
        OpaqueFunction(function=_slam),
        OpaqueFunction(function=_keepout),
        OpaqueFunction(function=_nav2),
        twist_mux,
        explorador,
    ])
