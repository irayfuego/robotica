"""Pruebas de construcción del lanzamiento sin ROS."""
import importlib.util
import os
from pathlib import Path
import sys
import types
import unittest
from unittest.mock import patch


class Node:
    def __init__(self, **kwargs):
        self.kwargs = kwargs


def load_launch():
    root = Path(__file__).resolve().parents[1]
    modules = {}
    for name in ('ament_index_python', 'ament_index_python.packages', 'launch',
                 'launch_ros', 'launch_ros.actions'):
        modules[name] = types.ModuleType(name)
    modules['ament_index_python.packages'].get_package_share_directory = lambda _: str(root)
    modules['launch'].LaunchDescription = lambda actions: actions
    modules['launch_ros.actions'].Node = Node
    spec = importlib.util.spec_from_file_location('ensayo', root / 'launch/nav2_ensayo.launch.py')
    module = importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules, modules):
        spec.loader.exec_module(module)
    return module


class TestEnsayo(unittest.TestCase):
    def test_requires_isolation(self):
        module = load_launch()
        with patch.dict(os.environ, {}, clear=True):
            with self.assertRaises(RuntimeError):
                module.generate_launch_description()

    def test_routes_and_lifecycle(self):
        module = load_launch()
        with patch.dict(os.environ, ROS_DOMAIN_ID='77',
                        ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST'):
            nodes = {n.kwargs['name']: n.kwargs for n in module.generate_launch_description()}
        self.assertNotIn('docking_server', nodes)
        self.assertNotIn('rrc_lite_node', nodes)
        for name in ('controller_server', 'behavior_server', 'velocity_smoother'):
            self.assertTrue(nodes[name]['parameters'][1]['enable_stamped_cmd_vel'])
        smoother = dict(nodes['velocity_smoother']['remappings'])
        self.assertEqual(smoother['cmd_vel'], '/nav2_ensayo/control')
        self.assertEqual(smoother['cmd_vel_smoothed'], '/nav2_ensayo/entrada_mux')
        monitor = nodes['collision_monitor']['parameters'][1]
        self.assertEqual(monitor['cmd_vel_in_topic'], '/nav2_ensayo/salida_mux')
        self.assertEqual(monitor['cmd_vel_out_topic'], '/nav2_ensayo/observacion')
        self.assertEqual(dict(nodes['twist_mux']['remappings'])['cmd_vel_out'],
                         monitor['cmd_vel_in_topic'])
        manager = nodes['lifecycle_manager_navigation']['parameters'][0]
        self.assertFalse(manager['autostart'])
        self.assertNotIn('docking_server', manager['node_names'])

    def test_mux_config(self):
        root = Path(__file__).resolve().parents[1]
        cfg = (root / 'config/twist_mux_ensayo.yaml').read_text(encoding='utf-8-sig')
        self.assertIn('priority: 255', cfg)
        self.assertIn('topic: /nav2_ensayo/entrada_mux', cfg)
        self.assertNotIn('topic: /cmd_vel', cfg)


if __name__ == '__main__':
    unittest.main()
