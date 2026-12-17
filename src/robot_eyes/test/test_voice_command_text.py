"""Pruebas de texto y reloj sin instanciar ROS, Vosk, Piper ni Gemini."""
import ast
from pathlib import Path
import re
import threading
from types import SimpleNamespace
import unicodedata
import unittest


SOURCE = Path(__file__).resolve().parents[1] / "robot_eyes" / "voice_command_node.py"


class VoiceTest(unittest.TestCase):
    def setUp(self):
        tree = ast.parse(SOURCE.read_text(encoding="utf-8-sig"), filename=str(SOURCE))
        nodes = [
            node
            for node in tree.body
            if (isinstance(node, ast.Assign)
                and any(isinstance(target, ast.Name) and target.id in {"DEFAULT_RULES", "_FURBI"}
                        for target in node.targets))
            or getattr(node, "name", "") in {"normalize", "VoiceCommandNode"}
        ]
        self.clock = 100.0
        env = {
            "HAS_ROS": False,
            "re": re,
            "unicodedata": unicodedata,
            "time": SimpleNamespace(monotonic=lambda: self.clock),
        }
        exec(compile(ast.Module(body=nodes, type_ignores=[]), str(SOURCE), "exec"), env)
        self.node = env["VoiceCommandNode"].__new__(env["VoiceCommandNode"])
        self.normalize = env["normalize"]
        self.node._rules = env["DEFAULT_RULES"]
        self.node._wake = "robot"
        self.node._conv_until = 0.0
        self.node._conv_sec = 45.0
        self.node._history = []
        self.node._gemini = None
        self.node._mute_lock = threading.Lock()
        self.node._mute_until = 0.0
        self.node._speaking_until = 0.0
        self.node._speech_hint = None
        self.node._tts_speed = 130
        self.node._mute_marg = 1.5
        self.published, self.actions, self.queries, self.logs = [], [], [], []
        for channel in ("voice_mode", "emotion", "behavior", "say", "tts_ctrl"):
            setattr(self.node, f"_pub_{channel}", channel)
        self.node._publish = lambda channel, message: self.published.append((channel, message))
        self.node._run_action = self.actions.append
        self.node._wants_vision = lambda _text: False
        self.node._dispatch_gemini = lambda text: self.queries.append(text) or True
        self.infos, self.debugs = [], []
        self.node.get_logger = lambda: SimpleNamespace(info=self.infos.append, warn=self.logs.append,
                                                       debug=self.debugs.append)

    def test_only_initial_full_wake_activates(self):
        self.node._gemini = object()
        for text in ("Hablemos de robótica", "Robótica educativa", "Robotito",
                     "El robot del taller", "Un robot, ¿qué sabes?", "El microrrobot"):
            with self.subTest(text=text):
                self.node._dispatch(text)
                self.assertEqual(self.queries, [])
                self.assertEqual(self.published, [])
        self.node._dispatch("¡RÓBOT, háblame de Saturno!")
        self.assertEqual(self.queries, ["hablame de saturno"])
        self.node._dispatch("¿Y de Marte?")
        self.assertEqual(self.queries[-1], "y de marte")
        self.clock += 45.0
        self.node._dispatch("¿Y de Venus?")
        self.assertEqual(len(self.queries), 2)

    def test_wake_after_short_greeting(self):
        self.node._gemini = object()
        self.node._dispatch("Oye robot, ¿qué hora es?")
        self.assertEqual(self.queries, ["que hora es"])
        self.node._conv_until = 0.0
        self.node._dispatch("Hola, robot")
        self.assertEqual(self.queries[-1], "hola robot")
        self.node._conv_until = 0.0
        self.node._dispatch("Bueno, vale, robot: cuéntame algo")
        self.assertEqual(self.queries[-1], "cuentame algo")
        self.node._conv_until = 0.0
        for text in ("Oye, el robot del taller", "Hola a todos, robot",
                     "Mira el robot", "Eh, eh, eh, robot", "Oye robótica"):
            with self.subTest(text=text):
                antes = len(self.queries)
                self.node._dispatch(text)
                self.assertEqual(len(self.queries), antes)

    def test_multiword_wake_has_token_boundary(self):
        self.node._gemini = object()
        self.node._wake = self.normalize("Óye robot")
        self.node._dispatch("Óye robotito cómo estás")
        self.assertEqual(self.queries, [])
        self.node._dispatch("Óye, robot. ¿Qué sabes?")
        self.assertEqual(self.queries, ["que sabes"])

    def test_disable_furby_before_generic_rule(self):
        for text in ("quita la voz de furbi", "deja de hablar como furbi",
                     "Robot, desactiva el modo Furby", "no hables como un furbi",
                     "Deja de hablar como un Furby", "¡QUITA LA VOZ DE FURBY!",
                     "no pongas la voz de furbi", "habla normal",
                     # Transcripciones reales de Vosk (prueba del 2026-12-16)
                     "quite la voz de four vi", "quita la voz de surubí",
                     "Quítame la voz de furbi", "apaga la voz de fur vi",
                     "Robot, quite el modo four bi"):
            with self.subTest(text=text):
                self.published.clear()
                self.node._dispatch(text)
                self.assertEqual(self.published[0], ("voice_mode", "normal"))
                self.assertEqual(self.queries, [])

    def test_legacy_voice_aliases(self):
        for text in ("furbi", "ahora habla como un furby", "pon voz de juguete",
                     "voz aguda", "four vi", "sur vi", "fur vi",
                     "pon la voz de four bi", "habla como un surubí"):
            with self.subTest(text=text):
                self.published.clear()
                self.node._dispatch(text)
                self.assertEqual(self.published[0], ("voice_mode", "furby"))

    def test_explicit_wake_with_gemini_failure_falls_back_to_local(self):
        self.node._gemini = object()
        self.node._dispatch_gemini = lambda text: self.queries.append(text) or False
        self.node._dispatch("Robot, quita la voz de Furbi")
        self.assertEqual(self.queries, ["quita la voz de furbi"])
        self.assertIn(("voice_mode", "normal"), self.published)

    def test_original_actions_with_accents_punctuation_and_priority(self):
        for text in ("¿Qué  hora es?", "Por favor, repítelo", "¡Cállate!",
                     "habla   más—alto", "deja de mirarme"):
            self.node._dispatch(text)
        self.assertEqual(self.actions, ["say_time", "tts_repeat", "tts_stop", "vol_up", "gaze_rest"])
        self.node._dispatch("ponte feliz")
        self.assertIn(("emotion", "happy"), self.published)

    def test_direct_vision_phrases_use_complete_words(self):
        wants_vision = type(self.node)._wants_vision
        self.assertTrue(wants_vision(self.node, self.normalize("Ahora dime, ¿qué ves?")))
        self.assertFalse(wants_vision(self.node, self.normalize("¿Qué vestuario recomiendas?")))

    def test_keywords_are_not_substrings(self):
        for text in ("furbitos", "holandés", "centroamor", "anormalidad",
                     "repiteconmigo", "silencioso", "penánsula"):
            with self.subTest(text=text):
                self.node._dispatch(text)
                self.assertEqual(self.published, [])
                self.assertEqual(self.actions, [])

    def test_real_stop_gives_echo_margin_and_resets_active_conversation(self):
        node = self.node
        node._conv_until = self.clock + 10
        node._cb_say_seen(SimpleNamespace(data="Prueba de conversación"))
        self.assertTrue(node._muted())
        self.clock = 101.0
        node._cb_behavior_seen(SimpleNamespace(data="speaking"))
        self.clock = 103.0
        node._cb_behavior_seen(SimpleNamespace(data="speaking_stop"))
        self.assertEqual(node._conv_until, 148.0)
        self.clock = 104.49
        self.assertTrue(node._muted())
        self.clock = 104.5
        self.assertFalse(node._muted())
        self.assertEqual(self.logs, [])

    def test_lost_stop_times_out_once_despite_duplicate_start(self):
        node = self.node
        node._cb_behavior_seen(SimpleNamespace(data="speaking"))
        self.clock = 115.0
        node._cb_behavior_seen(SimpleNamespace(data="speaking"))
        self.clock = 121.49
        self.assertTrue(node._muted())
        self.clock = 121.5
        self.assertFalse(node._muted())
        self.assertFalse(node._muted())
        self.assertEqual(len(self.logs), 1)
        self.assertIn("sin speaking_stop", self.logs[0])

    def test_estimated_speech_timeout_has_a_hard_cap(self):
        node = self.node
        node._cb_say_seen(SimpleNamespace(data="palabra " * 3000))
        self.clock = 101.0
        node._cb_behavior_seen(SimpleNamespace(data="speaking"))
        self.clock = 160.99
        self.assertTrue(node._muted())
        self.clock = 161.0
        self.assertFalse(node._muted())
        self.assertEqual(len(self.logs), 1)

    def test_short_estimate_and_following_speech_can_recover(self):
        node = self.node
        node._cb_say_seen(SimpleNamespace(data="Una frase breve"))
        self.clock = 101.0
        node._cb_behavior_seen(SimpleNamespace(data="speaking"))
        self.clock = 114.49
        self.assertTrue(node._muted())
        self.clock = 114.5
        self.assertFalse(node._muted())
        node._cb_behavior_seen(SimpleNamespace(data="speaking"))
        self.assertTrue(node._muted())
        node._cb_behavior_seen(SimpleNamespace(data="speaking_stop"))
        self.clock = 116.0
        self.assertFalse(node._muted())
        self.assertEqual(len(self.logs), 1)
