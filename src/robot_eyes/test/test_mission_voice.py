import pathlib
import sys
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1] / "robot_eyes"))
from mission_voice import MissionVoice


class MissionVoiceTest(unittest.TestCase):
    def setUp(self):
        self.v = MissionVoice()

    def test_confirm(self):
        self.assertIsNone(self.v.command("si", 0))
        self.assertIsNone(self.v.command("explora", 0))
        self.assertIn("Di sí", self.v.command("robot explora la casa", 1)[1])
        self.assertEqual(self.v.command("si", 2)[0], "iniciar")
        self.assertIsNone(self.v.command("si", 3))

    def test_timeout_and_cancel(self):
        self.v.command("explora la casa", 0)
        self.assertIsNone(self.v.command("si", 20))
        self.v.command("explora la casa", 21)
        self.assertEqual(self.v.command("para", 22), (None, "Confirmación cancelada."))
        self.assertIsNone(self.v.command("si", 23))
        self.assertIsNone(self.v.command("para de hablar", 24))

    def test_para_sin_mision_sigue_flujo_normal(self):
        self.assertIsNone(self.v.command("para", 0))
        self.assertIsNone(self.v.command("cancela la mision", 1)[0])
        self.v.status({"estado": "terminada"}, 2)
        self.assertIsNone(self.v.command("para", 3))

    def test_para_con_mision_activa_cancela(self):
        for estado in ("arrancando", "explorando", "volviendo"):
            self.v.status({"estado": estado}, 0)
            self.assertEqual(self.v.command("para", 1)[0], "cancelar")
        self.v.status({"estado": "guardando"}, 2)
        self.assertIsNone(self.v.command("cancela la mision", 3)[0])

    def test_state(self):
        self.assertIsNone(self.v.status([], 0))
        self.assertIsNotNone(self.v.status({"estado": "explorando"}, 1))
        self.assertIsNone(self.v.command("explora la casa", 2)[0])
        self.assertIsNone(self.v.status({"estado": "explorando"}, 3))
        self.assertIsNotNone(self.v.status({"estado": "explorando"}, 121))
        self.assertIsNotNone(self.v.status({"estado": "terminada"}, 122))
        self.assertIsNone(self.v.status({"estado": "terminada"}, 123))

class MissionHTTPTest(unittest.TestCase):
    def test_orders_use_only_allowed_routes(self):
        voice = MissionVoice()
        calls = []
        class FakeHTTP:
            def call(self, path, post=False):
                calls.append((path, post))
                return {"ok": True}
        voice.http = FakeHTTP()
        voice.request("iniciar")
        voice.request("cancelar")
        voice.get_status()
        self.assertEqual(calls, [("/mission-start", True), ("/mission-cancel", True),
                                 ("/mission", False)])

    def test_rejected_order(self):
        voice = MissionVoice()
        class FakeHTTP:
            def call(self, path, post=False):
                return {"ok": False}
        voice.http = FakeHTTP()
        with self.assertRaises(ValueError):
            voice.request("iniciar")
