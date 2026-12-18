import sys
from pathlib import Path as _P
sys.path.insert(0, str(_P(__file__).resolve().parent.parent / "scripts"))
import unittest
import g1_adaptadores as g


class Pruebas(unittest.TestCase):
    def setUp(self):
        self.doc = {"version": "2026-12-18_10-00-00_prueba",
                    "places": {"cocina": [1, 2, 0]}, "zones": []}
        self.plan = [{"op": "move", "place": "cocina"},
                     {"op": "speak", "text": "Llegué"}, {"op": "return"}]
        self.d = g.Dobles()

    def ejecutar(self, **kw):
        args = dict(plan=self.plan, doc=self.doc, version=lambda: self.doc["version"],
                    origen=[0, 0, 0], permiso=lambda a: True, dobles=self.d, simulacion=True)
        args.update(kw)
        return g.ejecutar(**args)

    def test_exito(self):
        self.ejecutar()
        self.assertEqual(self.d.eventos, [("NavigateToPose", [1, 2, 0]),
                                         ("/robot/say", "Llegué"),
                                         ("NavigateToPose", [0, 0, 0])])

    def test_opt_in_y_dobles(self):
        for kw in ({"simulacion": False}, {"dobles": object()}):
            with self.assertRaises(PermissionError):
                self.ejecutar(**kw)
        self.assertEqual(self.d.eventos, [])

    def test_validacion_completa(self):
        with self.assertRaises(ValueError):
            self.ejecutar(plan=self.plan + [{"op": "shell"}])
        self.assertEqual(self.d.eventos, [])

    def test_permiso_por_accion(self):
        with self.assertRaises(PermissionError):
            self.ejecutar(permiso=lambda a: a["op"] == "move")
        self.assertEqual(len(self.d.eventos), 1)

    def test_version_cambia(self):
        versiones = iter([self.doc["version"], self.doc["version"], "otra"])
        with self.assertRaises(RuntimeError):
            self.ejecutar(version=lambda: next(versiones))
        self.assertEqual(len(self.d.eventos), 1)

    def test_fallo_y_operacion_no_disponible(self):
        self.d.exito = False
        with self.assertRaises(RuntimeError):
            self.ejecutar()
        with self.assertRaises(ValueError):
            self.ejecutar(plan=[{"op": "buscar_persona"}])

    def test_gemini_local(self):
        with self.assertRaises(PermissionError):
            g.planificar("ve", self.doc, lambda _: "[]")
        plan = g.planificar("ve", self.doc, lambda p: '[{"op":"move","place":"cocina"}]',
                          simulacion=True)
        self.assertEqual(plan[0]["place"], "cocina")
        for respuesta in ("no json", '[{"op":"move","place":"otro"}]'):
            with self.assertRaises(ValueError):
                g.planificar("ve", self.doc, lambda _: respuesta, simulacion=True)

    def test_puente_simulado(self):
        eventos = []
        with self.assertRaises(PermissionError):
            g.TransporteSimulado(lambda p: True, lambda t: True)
        puente = g.TransporteSimulado(
            lambda p: eventos.append(("nav", p)) or True,
            lambda t: eventos.append(("say", t)) or True, simulacion=True)
        self.ejecutar(dobles=puente)
        self.assertEqual(len(eventos), 3)


if __name__ == "__main__":
    unittest.main()
