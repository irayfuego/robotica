"""Banco de regresión de F1 (Luna, 18-12-2026): acuses de volver y cancelar, estado
caducado, proceso muerto y versión sin grafo. Sin ROS: dobles de servicio y reloj."""
import json
import os
import sys
import tempfile
import threading
import unittest
from types import SimpleNamespace
from unittest.mock import patch

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "scripts"))
import mision as m
import mision_sim as sim


class Trigger:
    class Request:
        pass


class Futuro:
    def __init__(self, modo):
        self.modo = modo

    def add_done_callback(self, cb):
        if self.modo != "timeout":
            cb(self)

    def result(self):
        return SimpleNamespace(success=False, message="rechazado")


class Cliente:
    def __init__(self, modo):
        self.modo = modo

    def wait_for_service(self, **kw):
        return self.modo != "ausente"

    def call_async(self, req):
        return Futuro(self.modo)


class Plataforma(m.Plataforma):
    def __init__(self):
        self.t = 10
        self.activaciones = []
        self.paradas = 0

    def ahora(self):
        return self.t

    def estado_explorador(self):
        return {"estado": "explorando"}

    def guardar_version(self, *args):
        return dict(ok=True, grafo_ok=False, ident="prueba", yaml="sintetico.yaml")

    def comparar(self, *args):
        return {"veredicto": "PASA", "motivos": []}

    def activar(self, ident):
        self.activaciones.append(ident)

    def parar(self):
        self.paradas += 1


class Banco(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.p = Plataforma()
        self.m = m.Mision(self.p, m.ConfigMision(
            ref_yaml="referencia.yaml", auto_activar=True,
            ruta_estado=os.path.join(self.tmp.name, "estado.json")))
        self.m.estado = m.EXPLORANDO
        self.m._t_explorar = 10
        self.a = sim.AdaptadorSim.__new__(sim.AdaptadorSim)
        self.a._Trigger = Trigger
        self.a._lock = threading.Lock()
        self.a._estado = None

    def test_acuse_volver(self):
        respuestas = []
        for modo in ("ausente", "rechazo", "timeout"):
            self.a.cli_volver = Cliente(modo)
            llamar = self.a._llamar
            self.a._llamar = lambda cli: llamar(cli, espera_s=0)
            try:
                respuestas.append(self.a.pedir_volver())
            finally:
                self.a._llamar = llamar
        self.assertEqual([r[0] if r else None for r in respuestas],
                         [False, False, False])

    def test_llamar_distingue_fallos(self):
        for modo in ("ausente", "rechazo", "timeout"):
            ok, mensaje = self.a._llamar(Cliente(modo), espera_s=0)
            self.assertFalse(ok, modo)
            self.assertTrue(mensaje, modo)

    def test_acuse_cancelar(self):
        self.a.cli_cancelar = Cliente("rechazo")
        self.assertIsNotNone(self.a.cancelar())

    def test_no_anunciar_vuelta_sin_acuse(self):
        self.p.pedir_volver = lambda: (False, "rechazado")
        self.m._pedir_volver("prueba")
        self.assertNotEqual(self.m.estado, m.VOLVIENDO)

    def test_no_guardar_cancelacion_sin_acuse(self):
        self.p.cancelar = lambda: (False, "rechazado")
        self.m.cancelar()
        self.m._en_ruta()
        self.assertNotEqual(self.m.estado, m.GUARDANDO)

    def test_estado_congelado(self):
        self.a._on_estado(SimpleNamespace(data=json.dumps({"estado": "explorando"})))
        # Simula silencio prolongado sin esperar tiempo real.
        with patch.object(sim.time, "monotonic", return_value=1000000):
            self.assertIsNone(self.a.estado_explorador())

    def test_proceso_muerto(self):
        self.a._proc = SimpleNamespace(poll=lambda: 1)
        self.a._on_estado(SimpleNamespace(data='{"estado":"explorando"}'))
        self.assertIsNone(self.a.estado_explorador())

    def test_parcial_pasa_no_activa(self):
        self.m.estado = m.GUARDANDO
        self.m._guardar()
        self.assertFalse(self.m.version["grafo_ok"])
        self.assertEqual(self.m.estado, m.COMPARANDO)
        self.m._comparar()
        self.assertEqual(self.m.veredicto, "PASA")
        self.assertFalse(self.m.activada)
        self.assertEqual(self.p.activaciones, [])
        self.assertTrue(self.m.pendiente_revision)


if __name__ == "__main__":
    unittest.main()
