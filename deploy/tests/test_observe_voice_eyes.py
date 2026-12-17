"""Eventos de ojos y voz sintéticos; no inicia un grafo ROS."""
from contextlib import redirect_stdout
import io
from pathlib import Path
import runpy
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import patch

MODULE = runpy.run_path(str(Path(__file__).resolve().parents[1] /
                            "scripts" / "observe_voice_eyes.py"))
Measurements = MODULE["Measurements"]


class TestObserveVoiceEyes(unittest.TestCase):
    def report(self, m):
        out = io.StringIO()
        with redirect_stdout(out):
            rc = m.report()
        return rc, out.getvalue()

    def test_turno_y_cierre_renovado(self):
        m = Measurements()
        for event, when in (
                ("listening", 0), ("thinking_loop", 1), ("thinking_loop_stop", 3),
                ("conversation_start", 3.1), ("speaking", 4), ("speaking_stop", 5),
                ("conversation_start", 5), ("conversation_stop", 50)):
            m.on_behavior(event, when)
            if event in ("listening", "thinking_loop", "speaking"):
                m.on_state(event, when+.02)
        self.assertAlmostEqual(m.values["orden → estado listening"][0], 20)
        self.assertEqual(m.values["escucha → pensamiento"], [1000])
        self.assertEqual(m.values["fin de pensamiento → locución"], [1000])
        self.assertEqual(m.values["duración pensamiento"], [2000])
        self.assertEqual(m.values["última apertura/renovación → cierre"], [45000])
        self.assertEqual(m.events["renovaciones de conversación"], 1)
        self.assertFalse(m.issues)
        self.assertEqual(self.report(m)[0], 0)

    def test_perdidas_reorden_y_censura(self):
        m = Measurements()
        m.on_state("listening", 1)  # puede llegar antes por ser otro tópico
        m.on_behavior("listening", 1.1)
        m.on_state("listening", 5)  # demasiado tarde para asociar
        m.on_behavior("thinking_loop_stop", 6)
        m.on_behavior("speaking", 7)
        self.assertEqual(self.report(m)[0], 2)
        self.assertIn("intervalo censurado al acabar: locución", self.report(m)[1])
        self.assertEqual(m.issues["sin par inequívoco: listening"], 2)
        self.assertEqual(m.issues["cierre sin inicio inequívoco: pensamiento"], 1)

    def test_duplicados_y_solape_no_fabrican_latencias(self):
        m = Measurements()
        for label, now in (("listening", 1), ("listening", 1.1), ("thinking_loop", 2),
                           ("speaking", 3), ("listening", 3.2), ("thinking_loop_stop", 4),
                           ("speaking", 4.1), ("speaking_stop", 5)):
            m.on_behavior(label, now)
        self.assertNotIn("escucha → pensamiento", m.values)
        self.assertNotIn("fin de pensamiento → locución", m.values)
        self.assertNotIn("duración locución", m.values)
        self.assertEqual(m.issues["pensamiento y locución solapados"], 1)

    def test_ausencia_de_datos_y_etiqueta_privada(self):
        m = Measurements()
        m.on_behavior("texto que no debe salir", 1)
        m.on_state("texto que no debe salir", 2)
        rc, output = self.report(m)
        self.assertEqual(rc, 2)
        self.assertIn("SIN DATOS", output)
        self.assertNotIn("texto que no debe salir", output)

    def test_runtime_simulado_solo_dos_suscripciones(self):
        parameter_event = type("ParameterEvent", (), {})
        fake = SimpleNamespace(now=100.0)
        case = self

        class Node:
            def __init__(self, _name, **kwargs):
                case.assertFalse(kwargs["enable_rosout"] or kwargs["start_parameter_services"])
                case.assertFalse(kwargs["enable_logger_service"])
                case.assertEqual(dict(kwargs["parameter_overrides"]),
                                 {"start_type_description_service": False, "use_sim_time": False})
                self.create_publisher(parameter_event, "/parameter_events").publish(object())
                self.publishers = self.services = self.clients = []
                self.subscriptions = {}

            def create_subscription(self, _type, topic, callback, _qos):
                self.subscriptions[topic] = callback

            def destroy_node(self):
                case.assertEqual(set(self.subscriptions), {"/robot_eyes/behavior", "/robot_eyes/state"})

        def spin(node, timeout_sec):
            fake.now += timeout_sec
            if node.recording and not m.events:
                for topic in ("/robot_eyes/behavior", "/robot_eyes/state"):
                    node.subscriptions[topic](SimpleNamespace(data="listening"))

        mocks = {
            "rclpy": SimpleNamespace(init=lambda args: None, ok=lambda: True, spin_once=spin,
                                     try_shutdown=lambda: None),
            "rclpy.node": SimpleNamespace(Node=Node),
            "rclpy.parameter": SimpleNamespace(Parameter=lambda name, value: (name, value)),
            "rclpy.executors": SimpleNamespace(ExternalShutdownException=type("Shutdown", (Exception,), {})),
            "rcl_interfaces.msg": SimpleNamespace(ParameterEvent=parameter_event),
            "std_msgs.msg": SimpleNamespace(String=object()),
        }
        m = Measurements()
        observe = MODULE["observe"]
        with patch.dict(sys.modules, mocks), patch.dict(
                observe.__globals__, time=SimpleNamespace(monotonic=lambda: fake.now)),                 redirect_stdout(io.StringIO()):
            self.assertEqual(observe(m, 1, .2), 0)
        self.assertEqual(m.values["orden → estado listening"], [0])
