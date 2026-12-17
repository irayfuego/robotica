"""Colas de voz, fallos y eventos usando métodos reales con reloj simulado."""
import os
import queue
import threading
from types import SimpleNamespace
import unittest

import test_voice_command_text as fixtures


class TestRobustVoice(unittest.TestCase):
    def setUp(self):
        self.fixture = fixtures.VoiceTest()
        self.fixture.setUp()
        self.node = self.fixture.node
        type(self.node)._enqueue.__globals__.update(queue=queue, os=os)
        self.node._running = True

    def test_saturated_queue_and_expired_worker_items(self):
        node = self.node
        node._queue = queue.Queue(maxsize=1)
        node._enqueue("vieja", 100, 6)
        node._enqueue("descartada", 100, 6)
        self.assertIn("Cola de voz llena", self.fixture.logs[0])
        self.assertEqual(node._queue.get_nowait(), ("vieja", 100, 106, None))
        self.fixture.clock = 106
        items = iter([("vieja", 100, 106, None), ("nueva", 106, 112, None),
                      (0, 100, 106, 1)])

        def get(timeout):
            try:
                return next(items)
            except StopIteration:
                node._running = False
                raise queue.Empty

        seen = []
        node._queue = SimpleNamespace(get=get)
        node._handle_text = lambda *args: seen.append(args)
        node._worker_loop()
        self.assertEqual(seen, [("nueva", 106, 112)])
        self.assertEqual(sum("caducada" in entry for entry in self.fixture.logs), 2)

    def test_slot_replaced_or_expired_never_transcribes(self):
        node = self.node
        node._slot_locks = [threading.Lock(), threading.Lock()]
        node._slot_generation = [2, 0]
        node._tmp = "/tmp"
        node._cleanup = lambda *paths: None
        node._fetch_husky = lambda *args: self.fail("No debe traer el slot")
        node._process_husky(0, 100, 108, 1)
        self.fixture.clock = 108
        node._process_husky(0, 100, 108, 2)
        self.assertIn("sobrescrito", self.fixture.logs[0])
        self.assertIn("caducada", self.fixture.logs[1])

    def signals(self):
        return [v for k, v in self.fixture.published if k == "behavior" and v.startswith("conversation_")]

    def test_conversation_renewal_expiry_and_stale_capture(self):
        node = self.node
        node._gemini = object()
        node._dispatch("robot abre", captured=99)
        node._dispatch("robot abre", captured=99)  # ni wake explícito reasigna audio antiguo
        self.assertEqual(self.fixture.queries, ["abre"])
        self.assertEqual(self.signals(), ["conversation_start"])
        self.fixture.clock = 110
        node._dispatch("continúa", captured=109)
        self.fixture.clock = 115
        node._cb_behavior_seen(SimpleNamespace(data="speaking_stop"))
        self.assertEqual(node._conv_until, 160)
        self.assertEqual(self.signals(), ["conversation_start"]*3)
        self.fixture.clock = 160
        node._conversation_tick()
        node._conversation_tick()
        self.assertEqual(self.signals(), ["conversation_start"]*3 + ["conversation_stop"])

    def test_gemini_request_error_falls_back_once_and_stops_thinking(self):
        node = self.node
        node._dispatch_gemini = type(node)._dispatch_gemini.__get__(node)
        node._gemini = SimpleNamespace(dispatch=lambda *a, **k: self.fail("fallo simulado"))
        node._dispatch("robot dime la hora")
        self.assertEqual(self.fixture.actions, ["say_time"])
        self.assertEqual(self.fixture.published.count(("behavior", "thinking_loop_stop")), 1)
        self.assertEqual(self.signals(), [])

    def test_vision_error_handles_once_and_stops_thinking(self):
        node = self.node
        node._wants_vision = lambda _text: True
        node._capture_photo = lambda: self.fail("fallo simulado")
        node._gemini = object()
        node._dispatch("robot qué ves dime la hora")
        self.assertEqual(self.fixture.actions, [])
        self.assertEqual(sum(k == "say" for k, _ in self.fixture.published), 1)
        self.assertEqual(self.fixture.published.count(("behavior", "thinking_loop_stop")), 1)

    def test_uncertain_partial_output_is_not_replayed(self):
        node = self.node
        node._gemini = object()

        def writes_then_fails(_text):
            node._publish(node._pub_say, "respuesta ya emitida")
            raise RuntimeError("salida incierta")

        node._dispatch_gemini = writes_then_fails
        node._dispatch("robot dime la hora")
        self.assertEqual(self.fixture.actions, [])
        self.assertIn(("say", "respuesta ya emitida"), self.fixture.published)
        self.assertEqual(self.fixture.published.count(("behavior", "thinking_loop_stop")), 1)
