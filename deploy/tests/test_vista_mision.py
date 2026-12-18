"""Vista en vivo del panel de misiones: la escribe la misión, el panel solo la lee."""
import json
import os
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import mission_panel as p  # noqa: E402
import vista_mision as v  # noqa: E402


class Reloj:
    def __init__(self, t):
        self.t = t

    def __call__(self):
        return self.t


class EscritorTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.ruta = os.path.join(self.tmp.name, "vista.json")
        self.reloj = Reloj(1000.0)
        self.e = v.EscritorVista(self.ruta, inicio=1000.0, reloj=self.reloj)

    def tearDown(self):
        self.tmp.cleanup()

    def test_mapa_de_otra_mision_o_imposible_se_ignora(self):
        self.assertFalse(self.e.mapa(2, 1, [-1, 100], 990.0))
        self.assertFalse(self.e.mapa(2, 1, [-1, 100], 1005.0))
        self.assertTrue(self.e.mapa(2, 1, [-1, 100], 1000.5))

    def test_como_mucho_un_png_por_periodo(self):
        self.assertTrue(self.e.mapa(2, 1, [0, 0], 1000.0))
        self.reloj.t = 1004.0
        self.assertFalse(self.e.mapa(2, 1, [0, 0], 1004.0))
        self.reloj.t = 1005.0
        self.assertTrue(self.e.mapa(2, 1, [0, 0], 1005.0))

    def test_mapa_invalido_no_rompe(self):
        self.assertFalse(self.e.mapa(2, 2, [0], 1000.0))

    def test_escritura_atomica_y_lectura(self):
        self.e.mapa(2, 1, [-1, 100], 1000.0)
        self.e.escribir({"estado": "navegando", "metas_ok": 3})
        self.assertFalse(os.path.exists(self.ruta + ".tmp"))
        d = v.leer(self.ruta, ahora=1001.0)
        self.assertEqual(d["explorador"]["metas_ok"], 3)
        self.assertTrue(bytes.fromhex(d["png"]).startswith(b"\x89PNG"))

    def test_sin_mapa_todavia_solo_explorador(self):
        self.e.escribir({"estado": "eligiendo"})
        self.assertEqual(v.leer(self.ruta, ahora=1001.0), {"explorador": {"estado": "eligiendo"}})

    def test_estado_no_dict_se_omite(self):
        self.e.escribir("basura")
        self.assertEqual(v.leer(self.ruta, ahora=1001.0), {})


class LeerTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.ruta = os.path.join(self.tmp.name, "vista.json")

    def tearDown(self):
        self.tmp.cleanup()

    def escribe(self, d):
        with open(self.ruta, "w", encoding="utf-8") as f:
            f.write(d if isinstance(d, str) else json.dumps(d))

    def test_vista_caducada(self):
        self.escribe({"t": 100.0, "mapa_t": 100.0, "png": "ab", "explorador": {"a": 1}})
        self.assertEqual(v.leer(self.ruta, ahora=124.9)["png"], "ab")
        self.assertEqual(v.leer(self.ruta, ahora=125.0), {})

    def test_mapa_caducado_se_quita(self):
        self.escribe({"t": 200.0, "mapa_t": 170.0, "png": "ab", "explorador": {"a": 1}})
        self.assertEqual(v.leer(self.ruta, ahora=200.0), {"explorador": {"a": 1}})

    def test_fichero_ausente_o_corrupto(self):
        self.assertEqual(v.leer(self.ruta), {})
        self.escribe("{no es json")
        self.assertEqual(v.leer(self.ruta), {})
        self.escribe("[1, 2]")
        self.assertEqual(v.leer(self.ruta), {})


class PanelTest(unittest.TestCase):
    def test_panel_lee_la_vista_de_su_mision(self):
        with tempfile.TemporaryDirectory() as d:
            ruta = Path(d) / "mision.json"
            vista = v.EscritorVista(str(Path(d) / "vista.json"), inicio=0.0)
            vista.escribir({"estado": "navegando"})
            with patch.object(p, "_ruta", ruta), patch.object(p, "_vigente", return_value=True):
                self.assertEqual(p.muestra(), {"explorador": {"estado": "navegando"}})
            with patch.object(p, "_ruta", ruta), patch.object(p, "_vigente", return_value=False):
                self.assertEqual(p.muestra(), {})

    def test_el_panel_no_arranca_procesos_para_la_vista(self):
        with tempfile.TemporaryDirectory() as d:
            ruta = Path(d) / "mision.json"
            with patch.object(p, "_ruta", ruta), patch.object(p, "_vigente", return_value=True), \
                 patch.object(p.subprocess, "run") as run, patch.object(p.subprocess, "Popen") as popen:
                for _ in range(5):
                    p.muestra()
                run.assert_not_called()
                popen.assert_not_called()

    def test_la_mision_recibe_la_ruta_de_la_vista(self):
        with tempfile.TemporaryDirectory() as d, \
             patch.object(p, "habilitado", return_value=True), \
             patch.object(p, "BASE", Path(d)), patch.object(p, "MUNDO", Path(__file__)), \
             patch.object(p, "_proceso", None), patch.object(p.subprocess, "Popen") as popen:
            self.assertTrue(p.iniciar())
            argv = popen.call_args.args[0]
            i = argv.index("--vista")
            self.assertEqual(Path(argv[i + 1]).name, "vista.json")
            self.assertEqual(Path(argv[i + 1]).parent, Path(argv[argv.index("--estado") + 1]).parent)


if __name__ == "__main__":
    unittest.main()
