"""Pruebas de construcción de explorar.launch.py y de nav2_explorar.yaml, sin ROS."""
import importlib.util
import os
from pathlib import Path
import re
import sys
import types
import unittest
from unittest.mock import patch

RAIZ = Path(__file__).resolve().parents[1]
SRC = RAIZ.parent


class _Accion:
    def __init__(self, *args, **kwargs):
        self.args = args
        self.kwargs = kwargs


class Node(_Accion):
    pass


class ComposableNodeContainer(_Accion):
    pass


class ComposableNode(_Accion):
    pass


class IncludeLaunchDescription(_Accion):
    pass


class DeclareLaunchArgument(_Accion):
    pass


class OpaqueFunction(_Accion):
    pass


class LifecycleNode(_Accion):
    pass


class EmitEvent(_Accion):
    pass


class RegisterEventHandler(_Accion):
    pass


class LaunchConfiguration:
    def __init__(self, nombre):
        self.nombre = nombre

    def perform(self, contexto):
        return contexto[self.nombre]


VALORES = {
    'sim': 'true', 'mundo': '/tmp/mundo.yaml', 'semilla': '7', 'drive': '2wd',
    'composicion': 'true', 'slam_modo': 'async', 'slam_params': '/tmp/slam.yaml',
    'nav2_params': '/tmp/nav2.yaml', 'explorador': 'true', 'autoarranque': 'false',
    'slam_tf_periodo': '0.05', 'slam_grafo': '', 'slam_pose_grafo': '0,0,0',
    'tiempo_max_s': '900.0', 'keepout_mask': '',
}


def cargar():
    modulos = {}
    for nombre in ('ament_index_python', 'ament_index_python.packages', 'launch',
                   'launch.actions', 'launch.conditions', 'launch.launch_description_sources',
                   'launch.substitutions', 'launch_ros', 'launch_ros.actions',
                   'launch_ros.descriptions', 'launch_ros.parameter_descriptions',
                   'launch.events', 'launch_ros.event_handlers', 'launch_ros.events',
                   'launch_ros.events.lifecycle', 'lifecycle_msgs', 'lifecycle_msgs.msg'):
        modulos[nombre] = types.ModuleType(nombre)
    modulos['ament_index_python.packages'].get_package_share_directory = lambda p: '/share/' + p
    modulos['launch'].LaunchDescription = lambda acciones: acciones
    acciones = modulos['launch.actions']
    acciones.DeclareLaunchArgument = DeclareLaunchArgument
    acciones.IncludeLaunchDescription = IncludeLaunchDescription
    acciones.OpaqueFunction = OpaqueFunction
    acciones.EmitEvent = EmitEvent
    acciones.LogInfo = _Accion
    acciones.RegisterEventHandler = RegisterEventHandler
    modulos['launch.events'].matches_action = lambda a: ('coincide', a)
    modulos['launch_ros.actions'].LifecycleNode = LifecycleNode
    modulos['launch_ros.event_handlers'].OnStateTransition = _Accion
    modulos['launch_ros.events.lifecycle'].ChangeState = _Accion
    modulos['lifecycle_msgs.msg'].Transition = types.SimpleNamespace(
        TRANSITION_CONFIGURE=1, TRANSITION_ACTIVATE=3)
    modulos['launch.conditions'].IfCondition = lambda x: ('if', x)
    modulos['launch.launch_description_sources'].PythonLaunchDescriptionSource = lambda r: r
    modulos['launch.substitutions'].LaunchConfiguration = LaunchConfiguration
    modulos['launch_ros.actions'].Node = Node
    modulos['launch_ros.actions'].ComposableNodeContainer = ComposableNodeContainer
    modulos['launch_ros.descriptions'].ComposableNode = ComposableNode
    modulos['launch_ros.parameter_descriptions'].ParameterValue = lambda v, value_type: v
    sys.path.insert(0, str(SRC / 'rrc_lite_ros2'))
    try:
        spec = importlib.util.spec_from_file_location(
            'explorar_launch', RAIZ / 'launch/explorar.launch.py')
        modulo = importlib.util.module_from_spec(spec)
        with patch.dict(sys.modules, modulos):
            spec.loader.exec_module(modulo)
    finally:
        sys.path.remove(str(SRC / 'rrc_lite_ros2'))
    return modulo


def ctx(**cambios):
    c = dict(VALORES)
    c.update(cambios)
    return c


AISLADO = {'ROS_DOMAIN_ID': '77', 'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST'}


class TestExplorarLaunch(unittest.TestCase):
    def setUp(self):
        self.m = cargar()

    def test_modo_real_bloqueado(self):
        with patch.dict(os.environ, AISLADO):
            with self.assertRaisesRegex(RuntimeError, 'modo real'):
                self.m._comprobar_entorno(ctx(sim='false'))

    def test_requiere_dominio_aislado(self):
        with patch.dict(os.environ, {'ROS_DOMAIN_ID': '0'}, clear=True):
            with self.assertRaisesRegex(RuntimeError, 'ROS_DOMAIN_ID=77'):
                self.m._comprobar_entorno(ctx())
        with patch.dict(os.environ, AISLADO):
            self.assertEqual(self.m._comprobar_entorno(ctx()), [])

    def test_simulador_con_geometria_2wd(self):
        sim, base_tf, laser_tf = self.m._simulacion_y_tf(ctx())
        p = sim.kwargs['parameters'][0]
        self.assertAlmostEqual(p['laser_x'], 0.074)
        self.assertAlmostEqual(p['laser_yaw'], 1.5708)
        self.assertEqual(p['mundo'], '/tmp/mundo.yaml')
        self.assertIn('0.074', base_tf.kwargs['arguments'])
        self.assertIn('1.5708', laser_tf.kwargs['arguments'])
        sim4 = self.m._simulacion_y_tf(ctx(drive='4wd'))[0]
        self.assertEqual(sim4.kwargs['parameters'][0]['laser_x'], 0.0)

    def test_nav2_compuesto(self):
        (contenedor,) = self.m._nav2(ctx())
        self.assertIsInstance(contenedor, ComposableNodeContainer)
        self.assertEqual(contenedor.kwargs['executable'], 'component_container_isolated')
        # Sin el fichero en el contenedor, los costmaps (subnodos) usan valores por defecto.
        self.assertEqual(contenedor.kwargs['parameters'], ['/tmp/nav2.yaml'])
        comps = {c.kwargs['name']: c.kwargs for c in contenedor.kwargs['composable_node_descriptions']}
        gestor = comps.pop('lifecycle_manager_navigation')['parameters'][0]
        self.assertTrue(gestor['autostart'])
        self.assertEqual(sorted(gestor['node_names']), sorted(comps))
        for n in ('docking_server', 'smoother_server', 'waypoint_follower', 'amcl', 'map_server'):
            self.assertNotIn(n, comps)
        for n in ('controller_server', 'behavior_server', 'velocity_smoother'):
            self.assertEqual(dict(comps[n]['remappings'])['cmd_vel'], 'cmd_vel_nav')

    def test_nav2_keepout(self):
        # Sin máscara no se añade nada; con máscara, keepout_sim.yaml va al contenedor.
        self.assertEqual(self.m._keepout(ctx()), [])
        (contenedor,) = self.m._nav2(ctx(keepout_mask='/tmp/mascara.yaml'))
        params = contenedor.kwargs['parameters']
        self.assertEqual(params[0], '/tmp/nav2.yaml')
        self.assertTrue(params[1].endswith('keepout_sim.yaml'))
        for c in contenedor.kwargs['composable_node_descriptions']:
            if c.kwargs['name'] != 'lifecycle_manager_navigation':
                self.assertEqual(c.kwargs['parameters'], params)

    def test_nav2_sin_composicion(self):
        nodos = self.m._nav2(ctx(composicion='false'))
        self.assertTrue(all(isinstance(n, Node) for n in nodos))
        nombres = {n.kwargs['name'] for n in nodos}
        self.assertIn('lifecycle_manager_navigation', nombres)
        self.assertIn('collision_monitor', nombres)

    def test_slam_modo(self):
        slam, configurar, activar = self.m._slam(ctx())
        self.assertIsInstance(slam, LifecycleNode)
        self.assertEqual(slam.kwargs['executable'], 'async_slam_toolbox_node')
        self.assertEqual(slam.kwargs['parameters'][0], '/tmp/slam.yaml')
        self.assertEqual(slam.kwargs['parameters'][1]['transform_publish_period'], 0.05)
        self.assertEqual(slam.kwargs['parameters'][1]['transform_timeout'], 0.5)
        self.assertIsInstance(configurar, EmitEvent)
        self.assertIsInstance(activar, RegisterEventHandler)
        self.assertNotIn('map_file_name', slam.kwargs['parameters'][1])
        ret = self.m._slam(ctx(slam_grafo='/tmp/grafos/piso', slam_pose_grafo='1.5,-2,0.3'))[0]
        self.assertEqual(ret.kwargs['parameters'][1]['map_file_name'], '/tmp/grafos/piso')
        self.assertEqual(ret.kwargs['parameters'][1]['map_start_pose'], [1.5, -2.0, 0.3])
        with self.assertRaises(RuntimeError):
            self.m._slam(ctx(slam_grafo='/tmp/g', slam_pose_grafo='1,2'))
        sync = self.m._slam(ctx(slam_modo='sync'))[0]
        self.assertEqual(sync.kwargs['executable'], 'sync_slam_toolbox_node')
        with self.assertRaises(RuntimeError):
            self.m._slam(ctx(slam_modo='otro'))

    def test_mux_sale_a_cmd_vel(self):
        acciones = self.m.generate_launch_description()
        mux = [a for a in acciones if isinstance(a, Node) and a.kwargs.get('name') == 'twist_mux']
        self.assertEqual(dict(mux[0].kwargs['remappings'])['cmd_vel_out'], '/cmd_vel')


class TestNav2ExplorarYaml(unittest.TestCase):
    def setUp(self):
        self.txt = (RAIZ / 'config/nav2_explorar.yaml').read_text(encoding='utf-8')
        self.m = cargar()

    def seccion(self, nombre):
        m = re.search(r'^%s:\n(.*?)(?=^\S)' % nombre, self.txt + '\nfin:\n', re.S | re.M)
        self.assertIsNotNone(m, nombre)
        return m.group(1)

    def test_gestor_coincide_con_el_launch(self):
        gestor = self.seccion('lifecycle_manager_navigation')
        nombres = re.findall(r'^\s+- (\w+)$', gestor, re.M)
        self.assertEqual(nombres, [n for _, n, _ in self.m.NAV2_NODOS])

    def test_cadena_de_velocidades(self):
        cm = self.seccion('collision_monitor')
        self.assertIn('cmd_vel_in_topic: cmd_vel_smoothed', cm)
        self.assertIn('cmd_vel_out_topic: /cmd_vel/nav', cm)
        self.assertIn('source_timeout: 0.5', cm)
        mux = (RAIZ / 'config/twist_mux.yaml').read_text(encoding='utf-8')
        self.assertIn('topic:    /cmd_vel/nav', mux)
        for s in ('controller_server', 'behavior_server', 'velocity_smoother', 'collision_monitor'):
            self.assertIn('enable_stamped_cmd_vel: true', self.seccion(s))

    def test_ligero_para_la_pi(self):
        cs = self.seccion('controller_server')
        self.assertIn('RegulatedPurePursuitController', cs)
        self.assertIn('controller_frequency: 10.0', cs)
        self.assertIn('desired_linear_vel: 0.15', cs)
        self.assertNotIn('VoxelLayer', self.txt)
        self.assertNotIn('amcl', self.txt)
        self.assertIn('allow_unknown: false', self.seccion('planner_server'))
        # '' deja el árbol de comportamiento vacío: toda meta falla («Empty Tree»).
        self.assertNotRegex(self.txt, r"(?m)^\s+default_nav_to_pose_bt_xml:")
        bs = self.seccion('behavior_server')
        self.assertIn("behavior_plugins: ['spin', 'backup', 'wait']", bs)


if __name__ == '__main__':
    unittest.main()
