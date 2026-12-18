import json
from pathlib import Path
import tempfile
import unittest

import sys
from pathlib import Path as _P
sys.path.insert(0, str(_P(__file__).resolve().parent.parent / "scripts"))
import lugares as l


class PlacesTest(unittest.TestCase):
    def setUp(self):
        self.v = "2026-12-18_10-00-00_prueba"
        self.doc = {"version": self.v, "places": {"cocina": [1, 2, 0]},
                    "zones": [[[0.2, 0.2], [1.8, 0.2], [1.8, 1.8], [0.2, 1.8]]]}

    def test_validate(self):
        self.assertIs(l.validate(self.doc, self.v), self.doc)
        for v in ("otro",):
            with self.assertRaises(ValueError):
                l.validate(self.doc, v)

    def test_numbers(self):
        for bad in (float("nan"), float("inf"), True, "2"):
            with self.assertRaises(ValueError):
                l.number(bad)

    def test_degenerate(self):
        self.doc["zones"] = [[[0, 0], [1, 1], [2, 2]]]
        with self.assertRaises(ValueError):
            l.validate(self.doc, self.v)

    def test_plan(self):
        calls = []
        handlers = {k: lambda v: (calls.append(v) or True) for k in ("move", "vision", "speak")}
        plan = [{"op": "move", "place": "cocina"}, {"op": "vision", "text": "¿Puerta cerrada?"},
                {"op": "speak", "text": "He vuelto"}]
        l.run_plan(plan, self.doc, handlers, lambda: self.v)
        self.assertEqual(len(calls), 3)
        self.assertEqual(calls[0], [1, 2, 0])

    def test_reject_before_execution(self):
        calls = []
        for bad in ({"op": "shell", "text": "x"}, {"op": "move", "place": "otro"},
                    {"op": "move", "place": "cocina", "x": 4}, {"op": "speak", "text": ""}):
            with self.assertRaises(ValueError):
                l.run_plan([{"op": "move", "place": "cocina"}, bad], self.doc,
                           {"move": calls.append, "speak": calls.append}, lambda: self.v)
        self.assertEqual(calls, [])

    def test_failure_stops(self):
        with self.assertRaises(RuntimeError):
            l.run_plan([{"op": "move", "place": "cocina"}], self.doc, {"move": lambda _: False}, lambda: self.v)

    def test_return_and_search(self):
        calls = []
        handlers = {k: lambda v: (calls.append(v) or True) for k in ("return", "buscar_persona")}
        l.run_plan([{"op": "buscar_persona"}, {"op": "return"}], self.doc,
                   handlers, lambda: self.v, [3, 4, .5])
        self.assertEqual(calls, [None, [3, 4, .5]])
        with self.assertRaises(ValueError):
            l.validate_plan([{"op": "return"}], self.doc)

    def test_version_each_action(self):
        calls = []
        versions = iter([self.v, "otro"])
        with self.assertRaises(RuntimeError):
            l.run_plan([{"op": "move", "place": "cocina"}]*2, self.doc,
                       {"move": lambda v: (calls.append(v) or True)}, lambda: next(versions))
        self.assertEqual(len(calls), 1)

    def test_none_is_failure(self):
        with self.assertRaises(RuntimeError):
            l.run_plan([{"op": "move", "place": "cocina"}], self.doc,
                       {"move": lambda _: None}, lambda: self.v)

    def test_prompt(self):
        self.assertIn("cocina", l.gemini_prompt(self.doc))
        self.assertIn("buscar_persona", l.gemini_prompt(self.doc))

    def test_mask(self):
        img = l.mask(self.doc, 4, 4, 1, [0, 0, 0])
        self.assertTrue(img.startswith(b"P5\n4 4\n255\n"))
        pixels = img.split(b"\n", 3)[3]
        self.assertEqual(pixels[12], 0)
        self.assertEqual(pixels[3], 255)

    def test_rotated_origin(self):
        import math
        self.doc["zones"] = [[[-1.8, .2], [-.2, .2], [-.2, 1.8], [-1.8, 1.8]]]
        rotated = l.mask(self.doc, 4, 4, 1, [0, 0, math.pi/2])
        self.doc["zones"] = [[[.2, .2], [1.8, .2], [1.8, 1.8], [.2, 1.8]]]
        self.assertEqual(rotated, l.mask(self.doc, 4, 4, 1, [0, 0, 0]))
    def test_private_version_storage(self):
        with tempfile.TemporaryDirectory() as root:
            d = Path(root) / self.v
            d.mkdir()
            (d / (self.v + ".yaml")).write_text("resolution: 1\norigin: [0, 0, 0]\n")
            self.assertEqual(l.load(root, self.v)["places"], {})
            l.save(root, self.v, self.doc)
            self.assertEqual(l.load(root, self.v), self.doc)
            with self.assertRaises(ValueError):
                l.load(root, "../escape")

    def test_export(self):
        with tempfile.TemporaryDirectory() as root:
            d = Path(root) / self.v
            d.mkdir()
            (d / (self.v + ".yaml")).write_text("resolution: 1\norigin: [0, 0, 0]\n")
            (d / (self.v + ".pgm")).write_bytes(b"P5\n4 4\n255\n" + bytes([255]*16))
            l.save(root, self.v, self.doc)
            out = Path(root) / "export"
            l.export(root, self.v, out)
            self.assertTrue((out / "keepout.yaml").exists())
            with self.assertRaises(FileExistsError):
                l.export(root, self.v, out)


if __name__ == "__main__":
    unittest.main()
