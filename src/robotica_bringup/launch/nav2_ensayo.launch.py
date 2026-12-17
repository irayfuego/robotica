"""Ensayo Nav2 sin base ni docking. Requiere dominio local aislado."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    if (os.environ.get('ROS_DOMAIN_ID') != '77' or
            os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST'):
        raise RuntimeError('Se requiere ROS_DOMAIN_ID=77 y discovery LOCALHOST')
    cfg = os.path.join(get_package_share_directory('robotica_bringup'), 'config')
    params = os.path.join(cfg, 'nav2_params.yaml')
    mux_params = os.path.join(cfg, 'twist_mux_ensayo.yaml')
    root = '/nav2_ensayo'
    control = root + '/control'
    entrada = root + '/entrada_mux'
    salida = root + '/salida_mux'
    observado = root + '/observacion'
    stamped = {'enable_stamped_cmd_vel': True}
    specs = [
        ('nav2_controller', 'controller_server'),
        ('nav2_smoother', 'smoother_server'),
        ('nav2_planner', 'planner_server'),
        ('nav2_behaviors', 'behavior_server'),
        ('nav2_bt_navigator', 'bt_navigator'),
        ('nav2_waypoint_follower', 'waypoint_follower'),
        ('nav2_velocity_smoother', 'velocity_smoother'),
        ('nav2_collision_monitor', 'collision_monitor'),
    ]
    actions = []
    for package, name in specs:
        extra = {}
        remaps = []
        if name in ('controller_server', 'behavior_server'):
            extra = stamped
            remaps = [('cmd_vel', control)]
        elif name == 'velocity_smoother':
            extra = stamped
            remaps = [('cmd_vel', control), ('cmd_vel_smoothed', entrada)]
        elif name == 'collision_monitor':
            extra = dict(stamped, cmd_vel_in_topic=salida,
                         cmd_vel_out_topic=observado)
        actions.append(Node(package=package, executable=name, name=name,
                            output='screen', parameters=[params, extra],
                            remappings=remaps))
    actions.append(Node(package='twist_mux', executable='twist_mux',
                        name='twist_mux', output='screen', parameters=[mux_params],
                        remappings=[('cmd_vel_out', salida)]))
    actions.append(Node(package='nav2_lifecycle_manager',
                        executable='lifecycle_manager',
                        name='lifecycle_manager_navigation', output='screen',
                        parameters=[{'autostart': False, 'bond_timeout': 0.0,
                                     'node_names': [name for _, name in specs]}]))
    return LaunchDescription(actions)
