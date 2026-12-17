"""Panel y diagnóstico del reposo del LIDAR, offline (sin ROS, sin Pi, sin ejecutar nada)."""

import json
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import MagicMock, patch

from test_map_versions import mv  # añade deploy/scripts a sys.path
import panel_diagnostics as diag
import robot_panel


class ReposoSetTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.file = Path(temp.name) / "robot_lidar_reposo"
        patcher = patch.object(robot_panel, "LIDAR_REPOSO_FILE", str(self.file))
        patcher.start()
        self.addCleanup(patcher.stop)

    def runner(self, result=(0, "Set parameter successful")):
        calls = []

        def run(argv, timeout):
            calls.append((argv, timeout))
            return result
        return run, calls

    def test_valor_por_defecto_si_falta_o_es_invalido(self):
        self.assertEqual(robot_panel.get_lidar_reposo(), 0)
        for texto, esperado in (("0\n", 0), ("900", 900), (" 120 \n", 120), ("600", 600),
                                ("", 0), ("abc", 0), ("-5", 0), ("3601", 0),
                                ("1.5", 0), ("99999", 0)):
            with self.subTest(texto=texto):
                self.file.write_text(texto, encoding="ascii")
                self.assertEqual(robot_panel.get_lidar_reposo(), esperado)

    def test_rechaza_valores_no_permitidos_sin_tocar_nada(self):
        run, calls = self.runner()
        with patch.object(mv, "make_ros_runner", return_value=run):
            for malo in ("", "abc", "60", "-1", "300.0", "3600", "99999999999", " ", None, True, "٣٠٠"):
                with self.subTest(valor=malo):
                    self.assertEqual(robot_panel.do_action("lidar_reposo_set", malo)[0], 1)
        self.assertFalse(self.file.exists())
        self.assertEqual(calls, [])

    def test_valores_permitidos_se_guardan_y_se_aplican_en_vivo(self):
        for valor in robot_panel.LIDAR_REPOSO_VALORES:
            run, calls = self.runner()
            with self.subTest(valor=valor), patch.object(mv, "make_ros_runner", return_value=run):
                code, out = robot_panel.do_action("lidar_reposo_set", str(valor))
                self.assertEqual(code, 0, out)
                self.assertEqual(self.file.read_text(encoding="ascii"), "%d\n" % valor)
                self.assertEqual(robot_panel.get_lidar_reposo(), valor)
                (argv, _), = calls
                self.assertEqual(argv[:5], ["ros2", "param", "set", "/lidar_reposo", "idle_timeout_s"])
                self.assertEqual(argv[5], "%.1f" % valor)   # siempre real: el parámetro es double
        self.assertEqual(sorted(robot_panel.LIDAR_REPOSO_VALORES), [0, 120, 300, 900, 1800])

    def test_cero_significa_nunca_apagar(self):
        run, _ = self.runner()
        with patch.object(mv, "make_ros_runner", return_value=run):
            self.assertIn("nunca", robot_panel.do_action("lidar_reposo_set", "0")[1])

    def test_nodo_parado_guarda_y_avisa(self):
        run, _ = self.runner((1, "Node not found"))
        with patch.object(mv, "make_ros_runner", return_value=run):
            code, out = robot_panel.do_action("lidar_reposo_set", "900")
        self.assertEqual(code, mv.PARCIAL)
        self.assertIn("próximo arranque", out)
        self.assertEqual(self.file.read_text(encoding="ascii"), "900\n")

    def test_param_set_rechazado_no_se_da_por_aplicado(self):
        run, _ = self.runner((0, "Setting parameter failed: idle_timeout_s debe ser >= 0"))
        with patch.object(mv, "make_ros_runner", return_value=run):
            self.assertEqual(robot_panel.do_action("lidar_reposo_set", "300")[0], mv.PARCIAL)

    def test_fichero_no_escribible(self):
        run, calls = self.runner()
        with patch.object(robot_panel, "LIDAR_REPOSO_FILE", str(self.file.parent / "no" / "x")), \
             patch.object(mv, "make_ros_runner", return_value=run):
            self.assertEqual(robot_panel.do_action("lidar_reposo_set", "300")[0], 1)
        self.assertEqual(calls, [])


class DespertarTests(unittest.TestCase):
    def wake(self, salida, codigo=0):
        with patch.object(robot_panel, "panel_pub", return_value=(codigo, salida)) as pub:
            resultado = robot_panel.do_action("lidar_wake", "")
        self.assertEqual(pub.call_args.args[0], "lidar_wake")
        return resultado

    def test_respuestas(self):
        code, out = self.wake("SUSCRIPTORES 1\nBARRIDOS si\nESTADO girando")
        self.assertEqual(code, 0)
        self.assertIn("despierto", out)
        code, out = self.wake("SUSCRIPTORES 1\nBARRIDOS no\nESTADO arrancando", 0)
        self.assertEqual(code, mv.PENDIENTE)
        self.assertIn("arrancando", out)
        self.assertEqual(self.wake("SUSCRIPTORES 0\nBARRIDOS si\nESTADO desconocido", 3)[0], 0)
        code, out = self.wake("SUSCRIPTORES 0\nBARRIDOS no\nESTADO desconocido", 3)
        self.assertEqual(code, 1)
        self.assertIn("lidar_reposo", out)
        self.assertEqual(self.wake("Traceback sin formato", 1)[0], 1)

    def test_despertar_lidar_nunca_falla(self):
        with patch.object(robot_panel, "panel_pub", side_effect=OSError("sin bash")):
            self.assertFalse(robot_panel.despertar_lidar(5))
        with patch.object(robot_panel, "panel_pub",
                          return_value=(0, "SUSCRIPTORES 1\nBARRIDOS si\nESTADO girando")) as pub:
            self.assertTrue(robot_panel.despertar_lidar(5))
        self.assertEqual(pub.call_args.args, ("lidar_wake", "5"))
        self.assertGreater(pub.call_args.kwargs["timeout"], 5)

    def test_panel_pub_usa_el_entorno_del_panel_y_el_timeout_pedido(self):
        with patch.object(robot_panel, "sh", return_value=(0, "")) as sh:
            robot_panel.panel_pub("lidar_wake", "5", timeout=17)
        comando, tiempo = sh.call_args.args
        self.assertIn("source /opt/ros/jazzy/setup.bash", comando)
        self.assertIn("timeout 17 python3 /home/mimavi/panel_pub.py lidar_wake 5", comando)
        self.assertEqual(tiempo, 27)
        self.assertEqual(robot_panel.os.environ["ROS_DOMAIN_ID"], "0")


class ResumeDespiertaTests(unittest.TestCase):
    def setUp(self):
        self.eventos = []

    def resume(self, args, mode="mapping"):
        with patch.object(robot_panel, "get_mode", return_value=mode), \
             patch.object(robot_panel, "despertar_lidar",
                          side_effect=lambda *a: self.eventos.append("despertar")), \
             patch.object(mv, "resume_version",
                          side_effect=lambda *a, **k: self.eventos.append("resume") or (mv.PENDIENTE, "ok")):
            return robot_panel.do_action("resume_map", json.dumps(args))

    def test_despierta_antes_de_reanudar(self):
        code, _ = self.resume({"name": "a", "inicio": "primer_nodo", "confirmacion": "a"})
        self.assertEqual(code, mv.PENDIENTE)
        self.assertEqual(self.eventos, ["despertar", "resume"])

    def test_no_despierta_si_la_peticion_no_prosperaria(self):
        self.resume({"name": "a", "inicio": "primer_nodo", "confirmacion": "b"})
        self.resume({"name": "a", "inicio": "primer_nodo", "confirmacion": "a"}, mode="navigation")
        self.assertEqual(self.eventos, ["resume", "resume"])

    def test_guardar_mapa_no_despierta(self):
        with patch.object(robot_panel, "despertar_lidar") as wake, \
             patch.object(mv, "save_version", return_value=(0, "ok")):
            robot_panel.do_action("save_map", "casa")
        wake.assert_not_called()


class ObservadorTests(unittest.TestCase):
    def observer(self, nombres):
        o = diag.RosObserver.__new__(diag.RosObserver)
        o.last = {}
        o.topics = {'scan': (None, '/scan', 2)}
        o.node = SimpleNamespace(get_node_names=lambda: nombres, count_publishers=lambda t: 1)
        return o

    def test_sample_incluye_el_estado_del_reposo(self):
        o = self.observer(['lidar_reposo'])
        self.assertIsNone(o.sample()['lidar_reposo'])   # aún no se ha recibido nada
        for estado in diag.LIDAR_REPOSO_ESTADOS:
            o._record_lidar_reposo(SimpleNamespace(data=estado))
            self.assertEqual(o.sample()['lidar_reposo'], estado)
        o._record_lidar_reposo(SimpleNamespace(data='inventado'))
        self.assertIsNone(o.sample()['lidar_reposo'])

    def test_sin_el_nodo_el_estado_es_desconocido(self):
        o = self.observer(['bt_navigator'])
        o._record_lidar_reposo(SimpleNamespace(data='en_reposo'))
        self.assertIsNone(o.sample()['lidar_reposo'])
        self.assertEqual(o.sample()['activity']['scan'], {'recent': False, 'publisher': True})

    def test_suscripcion_aparte_fiable_y_transient_local(self):
        falsos = {name: MagicMock() for name in (
            'rclpy', 'rclpy.context', 'rclpy.executors', 'rclpy.qos', 'rclpy.signals',
            'nav_msgs', 'nav_msgs.msg', 'sensor_msgs', 'sensor_msgs.msg', 'std_msgs', 'std_msgs.msg')}
        with patch.dict(sys.modules, falsos):
            o = diag.RosObserver()
        subs = o.node.create_subscription.call_args_list
        por_topic = {c.args[1]: c for c in subs}
        self.assertEqual(set(por_topic), {'/scan', '/odom', '/plan', '/robot_eyes/state',
                                          '/robot/voice_mode', '/lidar_reposo/estado'})
        for topic, llamada in por_topic.items():
            self.assertEqual(llamada.kwargs.get('raw', False), topic != '/lidar_reposo/estado', topic)
        qos = falsos['rclpy.qos']
        qos.QoSProfile.assert_called_once_with(
            depth=1, history=qos.HistoryPolicy.KEEP_LAST,
            reliability=qos.ReliabilityPolicy.RELIABLE, durability=qos.DurabilityPolicy.TRANSIENT_LOCAL)
        self.assertIs(por_topic['/lidar_reposo/estado'].args[3], qos.QoSProfile.return_value)
        self.assertIs(por_topic['/scan'].args[3], qos.qos_profile_sensor_data)


class PaginaTests(unittest.TestCase):
    def test_textos_y_controles(self):
        page = robot_panel.PAGE
        self.assertIn('En pausa (sin barridos; el motor sigue girando): se reanuda al tocar el mando o con el botón Despertar', page)
        self.assertIn('arrancando…', page)
        self.assertIn('parando…', page)
        self.assertIn("act('lidar_wake')", page)
        self.assertIn("act('lidar_reposo_set'", page)
        self.assertIn('d.ros?.lidar_reposo', page)

    def test_el_valor_actual_se_inyecta_al_servir_la_pagina(self):
        respuestas = []
        handler = SimpleNamespace(path='/', _send=lambda *a: respuestas.append(a))
        with patch.object(robot_panel, 'get_lidar_reposo', return_value=900):
            robot_panel.Handler.do_GET(handler)
        codigo, cuerpo, _ = respuestas[0]
        self.assertEqual(codigo, 200)
        self.assertIn('actual=900;', cuerpo)
        self.assertNotIn('__LIDAR_REPOSO__', cuerpo)


if __name__ == '__main__':
    unittest.main()
