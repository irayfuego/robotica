"""Las frases oídas y dichas no van al registro en INFO (solo en DEBUG)."""
import ast
from pathlib import Path
from types import SimpleNamespace
import unittest

import test_voice_command_text as fixtures

PKG = Path(__file__).resolve().parents[1] / "robot_eyes"
SECRET = "mi clave del trastero es azul"
# Nombres que contienen lo que dice la persona o lo que contesta el robot.
PRIVATE_NAMES = {"text", "instruction", "result", "body", "txt", "rule"}
VISIBLE_LEVELS = {"info", "warn", "warning", "error", "fatal"}


class TestVoiceLogPrivacy(unittest.TestCase):
    def setUp(self):
        self.fixture = fixtures.VoiceTest()
        self.fixture.setUp()
        self.node = self.fixture.node
        self.node._running = True

    def visible(self):
        return self.fixture.infos + self.fixture.logs

    def test_recognized_phrase_only_in_debug(self):
        node = self.node
        node._pub_raw = "raw"
        node._dispatch = lambda *args: None
        node._handle_text(SECRET, 100, 106)
        self.assertTrue(any(SECRET in m for m in self.fixture.debugs))
        self.assertFalse(any(SECRET in m for m in self.visible()))
        self.assertIn("Voz reconocida (6 palabras).", self.fixture.infos)

    def test_gemini_answer_only_in_debug(self):
        node = self.node
        node._dispatch_gemini = type(node)._dispatch_gemini.__get__(node)
        node._gemini = SimpleNamespace(dispatch=lambda *a, **k: {
            "emotion": "happy", "behavior": None, "say": SECRET})
        self.assertTrue(node._dispatch_gemini("robot dime algo"))
        self.assertIn(("say", SECRET), self.fixture.published)
        self.assertTrue(any(SECRET in m for m in self.fixture.debugs))
        self.assertFalse(any(SECRET in m for m in self.visible()))
        self.assertFalse(any("dime algo" in m for m in self.visible()))


def _visible_log_calls(tree):
    for call in ast.walk(tree):
        if (isinstance(call, ast.Call) and isinstance(call.func, ast.Attribute)
                and call.func.attr in VISIBLE_LEVELS):
            owner = call.func.value
            if (isinstance(owner, ast.Call) and isinstance(owner.func, ast.Attribute)
                    and owner.func.attr == "get_logger"):
                yield call
            elif (isinstance(owner, ast.Attribute) and owner.attr == "_log"):
                yield call
        elif (isinstance(call, ast.Call) and isinstance(call.func, ast.Attribute)
              and call.func.attr == "_log"):
            yield call


def _leaks(call):
    """Nombres privados usados tal cual (no dentro de len() ni .get(clave) acotada)."""
    found = []

    def visit(node, inside_len=False):
        if isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and node.func.id == "len":
            for arg in node.args:
                visit(arg, True)
            return
        if isinstance(node, ast.Name) and node.id in PRIVATE_NAMES and not inside_len:
            found.append(node.id)
            return
        if (isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)
                and node.func.attr == "get" and not inside_len
                and isinstance(node.func.value, ast.Name) and node.func.value.id in PRIVATE_NAMES):
            key = node.args[0].value if node.args and isinstance(node.args[0], ast.Constant) else None
            if key in {"emotion", "behavior"}:
                return
            found.append("%s.get(%r)" % (node.func.value.id, key))
            return
        for child in ast.iter_child_nodes(node):
            visit(child, inside_len)

    for arg in call.args:
        visit(arg)
    return found


class TestNoPhrasesInVisibleLogs(unittest.TestCase):
    def test_sources_never_log_phrases_above_debug(self):
        for name in ("voice_command_node.py", "huskylens_tts_node.py"):
            source = (PKG / name).read_text(encoding="utf-8-sig")
            tree = ast.parse(source, filename=name)
            for call in _visible_log_calls(tree):
                with self.subTest(file=name, line=call.lineno):
                    self.assertEqual(_leaks(call), [])


if __name__ == "__main__":
    unittest.main()
