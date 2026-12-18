import sys
import unittest
from pathlib import Path
from unittest.mock import patch, Mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import mission_panel as p


class CacheTest(unittest.TestCase):
    def test_single_reader_and_expiry(self):
        ruta = Path("mision-a")
        with patch.object(p, "_vigente", return_value=True), patch.object(p, "_ruta", ruta), \
             patch.object(p, "_cache", {"ruta": ruta, "t": 90, "datos": {"png": "ab", "_mapa_t": __import__("time").time()}}), \
             patch.object(p, "_leyendo", False), patch.object(p, "_ultimo", 80), \
             patch.object(p.time, "monotonic", return_value=100), patch.object(p.threading, "Thread") as hilo:
            self.assertEqual(p.muestra(), {"png": "ab"})
            self.assertEqual(p.muestra(), {"png": "ab"})
            hilo.assert_called_once()
            hilo.return_value.start.assert_called_once()
            p._cache["datos"]["_mapa_t"] = 0
            self.assertEqual(p.muestra(), {})
            p._cache["t"] = 70
            self.assertEqual(p.muestra(), {})
            p._ruta = Path("mision-b")
            self.assertEqual(p.muestra(), {})

    def test_discard_finished_or_replaced(self):
        with patch.object(p, "_vigente", return_value=False), patch.object(p, "_cache", {}), \
             patch.object(p, "_leyendo", True), patch.object(p, "_leer_ros", return_value={"png": "ab"}):
            p._actualizar(Path("anterior"), 0)
            self.assertEqual(p._cache, {})
            self.assertFalse(p._leyendo)
            self.assertEqual(p.muestra(), {})

    def test_failure_releases_reader(self):
        with patch.object(p, "_vigente", return_value=True), patch.object(p, "_cache", {}), \
             patch.object(p, "_leyendo", True), patch.object(p, "_leer_ros", side_effect=OSError):
            p._actualizar(Path("a"), 0)
            self.assertFalse(p._leyendo)
            self.assertEqual(p._cache["datos"], {})


if __name__ == "__main__":
    unittest.main()
