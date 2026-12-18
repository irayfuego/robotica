"""Pruebas de mision.py con adaptador y reloj falsos (sin ROS).

Ejecutar:  python -m unittest discover -s deploy/tests -v
"""
import json
import os
import shutil
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "scripts"))
import mision as ms  # noqa: E402


class Falso(ms.Plataforma):
    """Adaptador falso: el reloj avanza a mano y las respuestas se programan."""

    def __init__(self):
        self.t = 0.0
        self.problemas = []
        self.esta_listo = True
        self.inicia = True
        self.exp = {"estado": "navegando", "metas_ok": 0, "distancia_m": 0.0, "tiempo_s": 0.0}
        self.bateria = None
        self.veredicto = {"veredicto": "PASA", "motivos": [], "metricas": {}}
        self.guardado = {"ok": True, "yaml": "/v/a/a.yaml", "grafo_ok": True,
                         "ident": "a", "error": None}
        self.fallar_en = None       # nombre del metodo que lanza excepcion
        self.acuses_volver = []     # respuestas programadas; vacío -> (True, "ok")
        self.acuses_cancelar = []
        self.llamadas = []

    def _reg(self, nombre, *a):
        self.llamadas.append(nombre)
        if self.fallar_en == nombre:
            raise RuntimeError("fallo simulado en %s" % nombre)

    def n(self, nombre):
        return self.llamadas.count(nombre)

    def ahora(self):
        return self.t

    def comprobar_previas(self):
        self._reg("previas")
        return list(self.problemas)

    def arrancar(self, grafo_ref):
        self._reg("arrancar")
        self.grafo_ref = grafo_ref

    def listo(self):
        self._reg("listo")
        return self.esta_listo

    def iniciar_exploracion(self):
        self._reg("iniciar")
        return self.inicia

    def estado_explorador(self):
        self._reg("estado")
        return dict(self.exp) if self.exp is not None else None

    def bateria_v(self):
        self._reg("bateria")
        return self.bateria

    def pedir_volver(self):
        self._reg("volver")
        return self.acuses_volver.pop(0) if self.acuses_volver else (True, "ok")

    def cancelar(self):
        self._reg("cancelar")
        return self.acuses_cancelar.pop(0) if self.acuses_cancelar else (True, "ok")

    def guardar_version(self, etiqueta, nota):
        self._reg("guardar")
        self.ultima_etiqueta, self.ultima_nota = etiqueta, nota
        return dict(self.guardado)

    def comparar(self, ref, nuevo):
        self._reg("comparar")
        return dict(self.veredicto)

    def activar(self, ident):
        self._reg("activar")
        self.activada = ident

    def parar(self):
        self._reg("parar")


class Base(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.mkdtemp()
        self.ruta = os.path.join(self.dir, "sub", "mision.json")
        self.p = Falso()

    def tearDown(self):
        shutil.rmtree(self.dir, ignore_errors=True)

    def cfg(self, **kw):
        kw.setdefault("ref_yaml", "/ref.yaml")
        kw.setdefault("ruta_estado", self.ruta)
        return ms.ConfigMision(**kw)

    def nueva(self, **kw):
        return ms.Mision(self.p, self.cfg(**kw))

    def hasta(self, m, estado, max_pasos=50, dt=1.0):
        for _ in range(max_pasos):
            if m.estado == estado:
                return
            m.paso()
            self.p.t += dt
        self.assertEqual(m.estado, estado)

    def explorando(self, **kw):
        m = self.nueva(**kw)
        self.hasta(m, ms.EXPLORANDO)
        return m

    def terminar_explorador(self, m, estado="terminado", **extra):
        self.p.exp = dict({"estado": estado, "metas_ok": 7, "distancia_m": 12.5,
                           "tiempo_s": 90.0}, **extra)
        self.hasta(m, ms.TERMINADA if estado == "terminado" else m.estado, max_pasos=10)

    def leer(self):
        with open(self.ruta, encoding="utf-8") as f:
            return json.load(f)


class TestCamino(Base):
    def test_feliz_pasa_sin_auto_activar_queda_pendiente(self):
        m = self.nueva()
        self.assertEqual(m.estado, ms.PREPARANDO)
        self.hasta(m, ms.EXPLORANDO)
        self.p.exp = {"estado": "terminado", "metas_ok": 7, "distancia_m": 12.5, "tiempo_s": 90.0}
        self.hasta(m, ms.TERMINADA)
        self.assertEqual(m.veredicto, "PASA")
        self.assertFalse(m.activada)
        self.assertTrue(m.pendiente_revision)
        self.assertEqual(self.p.n("activar"), 0)
        self.assertEqual(self.p.n("parar"), 1)
        d = self.leer()
        self.assertEqual(d["estado"], ms.TERMINADA)
        self.assertEqual(d["progreso"]["metas_ok"], 7)
        self.assertEqual(d["version"]["ident"], "a")
        self.assertEqual(d["veredicto"], "PASA")
        self.assertFalse(d["version"]["parcial"])

    def test_feliz_con_auto_activar(self):
        m = self.explorando(auto_activar=True)
        self.p.exp = {"estado": "terminado"}
        self.hasta(m, ms.TERMINADA)
        self.assertTrue(m.activada)
        self.assertEqual(self.p.activada, "a")
        self.assertFalse(m.pendiente_revision)
        self.assertEqual(self.p.n("parar"), 1)

    def test_sin_grafo_no_se_activa_aunque_pase(self):
        self.p.guardado = dict(self.p.guardado, grafo_ok=False)
        m = self.explorando(auto_activar=True)
        self.p.exp = {"estado": "terminado"}
        self.hasta(m, ms.TERMINADA)
        self.assertEqual(m.veredicto, "PASA")
        self.assertFalse(m.activada)
        self.assertEqual(self.p.n("activar"), 0)
        self.assertTrue(m.pendiente_revision)
        self.assertTrue(any("sin grafo" in x for x in m.motivos_comparacion))

    def test_estados_intermedios_pasan_por_guardando_y_comparando(self):
        m = self.explorando()
        self.p.exp = {"estado": "terminado"}
        vistos = []
        for _ in range(10):
            m.paso()
            vistos.append(m.estado)
            if m.final:
                break
        self.assertIn(ms.GUARDANDO, vistos)
        self.assertIn(ms.COMPARANDO, vistos)

    def test_comparador_falla_no_activa(self):
        self.p.veredicto = {"veredicto": "FALLA", "motivos": ["muy distinto"], "metricas": {}}
        m = self.explorando(auto_activar=True)
        self.p.exp = {"estado": "terminado"}
        self.hasta(m, ms.TERMINADA)
        self.assertFalse(m.activada)
        self.assertTrue(m.pendiente_revision)
        self.assertEqual(self.p.n("activar"), 0)
        self.assertEqual(self.leer()["motivos_comparacion"], ["muy distinto"])

    def test_sin_referencia_es_no_comparable(self):
        m = self.nueva(ref_yaml=None, auto_activar=True)
        self.hasta(m, ms.EXPLORANDO)
        self.p.exp = {"estado": "terminado"}
        self.hasta(m, ms.TERMINADA)
        self.assertEqual(m.veredicto, "NO_COMPARABLE")
        self.assertEqual(self.p.n("comparar"), 0)
        self.assertEqual(self.p.n("activar"), 0)

    def test_grafo_se_pasa_al_arrancar(self):
        m = ms.Mision(self.p, self.cfg(), grafo_ref="/g/prefijo")
        self.hasta(m, ms.ARRANCANDO)
        self.assertEqual(self.p.grafo_ref, "/g/prefijo")


class TestLimites(Base):
    def test_limite_de_tiempo_pide_volver_una_sola_vez(self):
        m = self.explorando(tiempo_max_s=100, margen_regreso_s=30)
        t0 = m._t_explorar
        self.p.t = t0 + 69
        m.paso()
        self.assertEqual(self.p.n("volver"), 0)
        self.p.t = t0 + 71
        m.paso()
        self.assertEqual(m.estado, ms.VOLVIENDO)
        self.assertEqual(self.p.n("volver"), 1)
        for _ in range(5):
            self.p.t += 1
            m.paso()
        self.assertEqual(self.p.n("volver"), 1)
        self.assertEqual(m.motivo, "limite de tiempo")

    def test_bateria_baja_pide_volver(self):
        m = self.explorando(bateria_min_v=7.0)
        self.p.bateria = 7.4
        m.paso()
        self.assertEqual(self.p.n("volver"), 0)
        self.p.bateria = 6.8
        m.paso()
        m.paso()
        self.assertEqual(self.p.n("volver"), 1)
        self.assertEqual(m.estado, ms.VOLVIENDO)
        self.assertEqual(m.motivo, "bateria baja")
        self.assertEqual(self.leer()["motivo"], "bateria baja")

    def test_tiempo_duro_sin_regreso_es_fallo_con_parcial(self):
        m = self.explorando(tiempo_max_s=100, margen_regreso_s=30)
        self.p.t += 131
        self.hasta(m, ms.FALLIDA, max_pasos=10)
        self.assertEqual(self.p.n("cancelar"), 1)
        self.assertTrue(m.version["parcial"])
        self.assertFalse(m.activada)
        self.assertEqual(self.p.n("parar"), 1)

    def test_explorador_que_ya_vuelve_pasa_a_volviendo(self):
        m = self.explorando()
        self.p.exp = {"estado": "volviendo", "motivo": "sin fronteras"}
        m.paso()
        self.assertEqual(m.estado, ms.VOLVIENDO)
        self.assertEqual(self.p.n("volver"), 0)


class TestRefresco(Base):
    def test_json_se_refresca_con_estado_fijo(self):
        m = self.explorando()
        d0 = self.leer()
        self.assertEqual(d0["estado"], ms.EXPLORANDO)
        self.p.t += 3
        self.p.exp = {"estado": "navegando", "metas_ok": 4, "distancia_m": 5.0, "tiempo_s": 20.0}
        m.paso()
        d1 = self.leer()
        self.assertEqual(d1["estado"], ms.EXPLORANDO)
        self.assertEqual(d1["progreso"]["metas_ok"], 4)
        self.assertGreater(d1["t_mono"], d0["t_mono"])
        # sin cambios y antes de 2 s: no reescribe; pasados 2 s, refresca solo "t"
        self.p.t += 1
        m.paso()
        self.assertEqual(self.leer()["t_mono"], d1["t_mono"])
        self.p.t += 2
        m.paso()
        self.assertGreater(self.leer()["t_mono"], d1["t_mono"])
        # un cambio de metas refresca de inmediato
        self.p.t += 0.1
        self.p.exp["metas_ok"] = 5
        m.paso()
        self.assertEqual(self.leer()["progreso"]["metas_ok"], 5)

    def test_bateria_en_json_y_eventos_espaciados(self):
        m = self.explorando(bateria_min_v=7.0)
        self.p.bateria = 7.8
        for _ in range(20):
            self.p.t += 1
            m.paso()
        self.assertEqual(self.leer()["bateria_v"], 7.8)
        with open(os.path.splitext(self.ruta)[0] + ".jsonl", encoding="utf-8") as f:
            bat = [json.loads(l) for l in f if '"bateria"' in l]
        self.assertLessEqual(len(bat), 2)
        self.p.bateria = 6.9
        m.paso()
        with open(os.path.splitext(self.ruta)[0] + ".jsonl", encoding="utf-8") as f:
            bat2 = [json.loads(l) for l in f if '"bateria"' in l]
        self.assertEqual(bat2[-1]["bateria_v"], 6.9)
        self.assertEqual(m.estado, ms.VOLVIENDO)

    def test_t_es_hora_de_pared(self):
        import time
        self.p.t = 56000.0       # reloj monotonico falso
        m = self.explorando()
        d = self.leer()
        self.assertLess(abs(d["t"] - time.time()), 60)
        self.assertGreaterEqual(d["t_mono"], 56000.0)
        with open(os.path.splitext(self.ruta)[0] + ".jsonl", encoding="utf-8") as f:
            for l in f:
                self.assertLess(abs(json.loads(l)["t"] - time.time()), 60)

    def test_bateria_none_en_json(self):
        m = self.explorando()
        m.paso()
        self.assertIsNone(self.leer()["bateria_v"])


class TestFallos(Base):
    def test_explorador_fallo_guarda_parcial_sin_activar(self):
        m = self.explorando(auto_activar=True)
        self.p.exp = {"estado": "fallo", "motivo": "no puede volver"}
        self.hasta(m, ms.FALLIDA, max_pasos=10)
        self.assertEqual(self.p.n("guardar"), 1)
        self.assertIn("parcial", self.p.ultima_etiqueta)
        self.assertTrue(m.version["parcial"])
        self.assertEqual(self.p.n("comparar"), 0)
        self.assertEqual(self.p.n("activar"), 0)
        self.assertFalse(m.activada)
        self.assertIn("no puede volver", m.motivo)
        self.assertEqual(self.p.n("parar"), 1)

    def test_fallo_al_guardar_es_fallida(self):
        self.p.guardado = {"ok": False, "yaml": None, "grafo_ok": False, "ident": None,
                           "error": "disco lleno"}
        m = self.explorando()
        self.p.exp = {"estado": "terminado"}
        self.hasta(m, ms.FALLIDA, max_pasos=10)
        self.assertIn("disco lleno", m.motivo)
        self.assertEqual(self.p.n("parar"), 1)
        self.assertEqual(self.p.n("activar"), 0)

    def test_excepcion_del_adaptador(self):
        self.p.fallar_en = "estado"
        m = self.explorando()
        for _ in range(3):
            m.paso()
        self.assertEqual(m.estado, ms.FALLIDA)
        self.assertIn("fallo simulado", m.motivo)
        self.assertEqual(self.p.n("parar"), 1)
        for _ in range(3):      # un paso tras el final no hace nada
            m.paso()
        self.assertEqual(self.p.n("parar"), 1)
        self.assertIn("fallo simulado", self.leer()["motivo"])

    def test_excepcion_al_arrancar(self):
        self.p.fallar_en = "arrancar"
        m = self.nueva()
        for _ in range(3):
            m.paso()
        self.assertEqual(m.estado, ms.FALLIDA)
        self.assertEqual(self.p.n("parar"), 1)

    def test_timeout_de_arranque(self):
        self.p.esta_listo = False
        m = self.nueva(timeout_arranque_s=60)
        self.hasta(m, ms.ARRANCANDO)
        self.p.t += 59
        m.paso()
        self.assertEqual(m.estado, ms.ARRANCANDO)
        self.p.t += 2
        m.paso()
        self.assertEqual(m.estado, ms.FALLIDA)
        self.assertIn("timeout", m.motivo)
        self.assertEqual(self.p.n("parar"), 1)
        self.assertEqual(self.p.n("iniciar"), 0)

    def test_previas_con_problemas_no_arranca(self):
        self.p.problemas = ["falta el mundo", "otro ensayo en marcha"]
        m = self.nueva()
        m.paso()
        self.assertEqual(m.estado, ms.FALLIDA)
        self.assertEqual(self.p.n("arrancar"), 0)
        self.assertIn("falta el mundo", m.motivo)
        self.assertLessEqual(self.p.n("parar"), 1)


class TestCancelacion(Base):
    def test_cancelar_durante_exploracion(self):
        m = self.explorando(auto_activar=True)
        m.cancelar()
        self.hasta(m, ms.CANCELADA, max_pasos=10)
        self.assertEqual(self.p.n("cancelar"), 1)
        self.assertEqual(self.p.n("guardar"), 1)
        self.assertTrue(m.version["parcial"])
        self.assertEqual(self.p.n("activar"), 0)
        self.assertEqual(self.p.n("parar"), 1)

    def test_cancelar_mientras_arranca_no_guarda(self):
        self.p.esta_listo = False
        m = self.nueva()
        self.hasta(m, ms.ARRANCANDO)
        m.cancelar()
        m.paso()
        self.assertEqual(m.estado, ms.CANCELADA)
        self.assertEqual(self.p.n("guardar"), 0)
        self.assertEqual(self.p.n("parar"), 1)


class TestPersistencia(Base):
    def test_recuperacion_tras_reinicio(self):
        m = self.explorando()
        self.assertEqual(self.leer()["estado"], ms.EXPLORANDO)
        # «se cae el proceso»: otra Mision sobre el mismo fichero
        n_antes = self.p.n("parar")
        m2 = ms.Mision(Falso(), self.cfg())
        self.assertTrue(m2.recuperada)
        with open(os.path.splitext(self.ruta)[0] + ".jsonl", encoding="utf-8") as f:
            eventos = [json.loads(l) for l in f if l.strip()]
        rec = [e for e in eventos if e.get("evento") == "recuperacion"]
        self.assertEqual(len(rec), 1)
        self.assertEqual(rec[0]["motivo"], "reinicio")
        self.assertEqual(self.p.n("parar"), n_antes)

    def test_recuperacion_marca_fallida_antes_de_nada(self):
        os.makedirs(os.path.dirname(self.ruta))
        with open(self.ruta, "w", encoding="utf-8") as f:
            json.dump({"estado": "explorando", "motivo": ""}, f)
        visto = {}
        original = ms.Mision._persistir

        def espia(self_):
            if "d" not in visto:
                with open(self_.ruta, encoding="utf-8") as f:
                    visto["d"] = json.load(f)
            return original(self_)
        ms.Mision._persistir = espia
        try:
            ms.Mision(Falso(), self.cfg())
        finally:
            ms.Mision._persistir = original
        self.assertEqual(visto["d"]["estado"], ms.FALLIDA)
        self.assertEqual(visto["d"]["motivo"], "reinicio")

    def test_estado_final_previo_no_se_toca(self):
        m = self.explorando()
        self.p.exp = {"estado": "terminado"}
        self.hasta(m, ms.TERMINADA)
        m2 = ms.Mision(Falso(), self.cfg())
        self.assertFalse(m2.recuperada)

    def test_json_corrupto_se_ignora(self):
        os.makedirs(os.path.dirname(self.ruta))
        with open(self.ruta, "w", encoding="utf-8") as f:
            f.write("{no es json")
        m = self.nueva()
        self.assertFalse(m.recuperada)
        self.assertEqual(self.leer()["estado"], ms.PREPARANDO)

    def test_escritura_atomica_json_siempre_valido(self):
        # Cada vez que se publica un estado, el fichero visible ya es JSON valido.
        vistos = []
        original = os.replace

        def espia(src, dst):
            if dst == self.ruta:
                with open(src, encoding="utf-8") as f:
                    json.load(f)             # el temporal ya es valido antes de publicarlo
                vistos.append(1)
            return original(src, dst)
        ms.os.replace = espia
        try:
            m = self.explorando()
            self.p.exp = {"estado": "terminado", "metas_ok": 3}
            self.hasta(m, ms.TERMINADA)
        finally:
            ms.os.replace = original
        self.assertGreater(len(vistos), 5)
        self.assertEqual(self.leer()["estado"], ms.TERMINADA)
        self.assertFalse(os.path.exists(self.ruta + ".tmp"))

    def test_jsonl_solo_claves_permitidas(self):
        self.p.bateria = 7.5
        m = self.explorando(tiempo_max_s=100, margen_regreso_s=30)
        self.p.t += 80
        m.paso()
        self.p.exp = {"estado": "terminado", "metas_ok": 2, "distancia_m": 4.0,
                      "tiempo_s": 10.0, "texto_voz": "hola", "nombre": "secreto"}
        self.hasta(m, ms.TERMINADA)
        with open(os.path.splitext(self.ruta)[0] + ".jsonl", encoding="utf-8") as f:
            lineas = [json.loads(l) for l in f if l.strip()]
        self.assertGreater(len(lineas), 4)
        for e in lineas:
            self.assertLessEqual(set(e), ms.CLAVES_EVENTO)
        self.assertNotIn("secreto", json.dumps(lineas))
        self.assertNotIn("secreto", json.dumps(self.leer()))

    def test_el_evento_filtra_claves_no_permitidas(self):
        m = self.nueva()
        m._evento("prueba", estado="x", voz="no debe salir", nombre="tampoco")
        with open(os.path.splitext(self.ruta)[0] + ".jsonl", encoding="utf-8") as f:
            ult = json.loads(f.read().strip().splitlines()[-1])
        self.assertNotIn("voz", ult)
        self.assertNotIn("nombre", ult)


class TestAcusesYSilencio(Base):
    """Hallazgos del banco de regresión de Luna y la revisión de Astra (18-12)."""

    def test_volver_sin_acuse_no_anuncia_y_reintenta(self):
        m = self.explorando(tiempo_max_s=100, margen_regreso_s=30)
        self.p.acuses_volver = [(False, "rechazado")]
        self.p.t = 80.0
        m.paso()
        self.assertEqual(m.estado, ms.EXPLORANDO)
        m.paso()                      # segundo intento con acuse
        self.assertEqual(m.estado, ms.VOLVIENDO)
        self.assertEqual(self.p.n("volver"), 2)

    def test_volver_sin_acuse_escala_a_cancelar(self):
        m = self.explorando(tiempo_max_s=100, margen_regreso_s=30)
        self.p.acuses_volver = [(False, "rechazado")] * 3
        self.p.t = 80.0
        self.hasta(m, ms.FALLIDA, max_pasos=10, dt=0.5)
        self.assertEqual(self.p.n("volver"), 3)
        self.assertEqual(self.p.n("cancelar"), 1)
        self.assertTrue(m.version["parcial"])
        self.assertIn("no acepta volver", m.motivo)
        self.assertEqual(self.p.n("parar"), 1)

    def test_cancelar_sin_acuse_no_guarda(self):
        m = self.explorando()
        self.p.acuses_cancelar = [(False, "rechazado")] * 3
        m.cancelar()
        m.paso()
        self.assertNotEqual(m.estado, ms.GUARDANDO)
        self.hasta(m, ms.FALLIDA, max_pasos=5)
        self.assertEqual(self.p.n("cancelar"), 3)
        self.assertEqual(self.p.n("guardar"), 0)
        self.assertIsNone(m.version)
        self.assertIn("parada forzada", m.motivo)
        self.assertEqual(self.p.n("parar"), 1)

    def test_cancelar_con_acuse_tras_un_fallo(self):
        m = self.explorando()
        self.p.acuses_cancelar = [(False, "sin respuesta")]
        m.cancelar()
        self.hasta(m, ms.CANCELADA, max_pasos=6)
        self.assertEqual(self.p.n("cancelar"), 2)
        self.assertTrue(m.version["parcial"])

    def test_respuesta_vacia_no_es_acuse(self):
        m = self.explorando()
        self.p.acuses_cancelar = [None, None, None]
        m.cancelar()
        self.hasta(m, ms.FALLIDA, max_pasos=5)
        self.assertEqual(self.p.n("guardar"), 0)

    def test_explorador_mudo_falla_sin_esperar_al_limite(self):
        m = self.explorando(tiempo_max_s=1800, silencio_max_s=10)
        t0 = self.p.t
        self.p.exp = None
        self.hasta(m, ms.FALLIDA, max_pasos=20)
        self.assertLess(self.p.t - t0, 15)
        self.assertIn("sin estado del explorador", m.motivo)
        self.assertTrue(m.version["parcial"])

    def test_muestras_validas_mantienen_viva_la_mision(self):
        m = self.explorando(silencio_max_s=10)
        for _ in range(30):
            m.paso()
            self.p.t += 1.0
        self.assertEqual(m.estado, ms.EXPLORANDO)

    def test_reinicio_conserva_la_mision_interrumpida(self):
        m = self.explorando()
        self.assertEqual(m.estado, ms.EXPLORANDO)
        m2 = self.nueva()
        self.assertTrue(m2.recuperada)
        previo = os.path.splitext(self.ruta)[0] + ".interrumpida.json"
        with open(previo, encoding="utf-8") as f:
            d = json.load(f)
        self.assertEqual(d["estado"], ms.FALLIDA)
        self.assertEqual(d["motivo"], "reinicio")
        self.assertFalse(d["activada"])


class TestReal(unittest.TestCase):
    def test_adaptador_real_bloqueado(self):
        d = tempfile.mkdtemp()
        try:
            r = ms.AdaptadorReal()
            self.assertEqual(r.comprobar_previas(),
                             ["modo real bloqueado hasta las pruebas supervisadas C3/D4"])
            m = ms.Mision(r, ms.ConfigMision(ruta_estado=os.path.join(d, "m.json")))
            m.paso()
            self.assertEqual(m.estado, ms.FALLIDA)
            self.assertIn("bloqueado", m.motivo)
            with self.assertRaises(NotImplementedError):
                r.arrancar(None)
        finally:
            shutil.rmtree(d, ignore_errors=True)

    def test_base_lanza_not_implemented(self):
        p = ms.Plataforma()
        for nombre, args in (("ahora", ()), ("comprobar_previas", ()), ("listo", ()),
                             ("estado_explorador", ()), ("guardar_version", ("e", "n")),
                             ("parar", ())):
            with self.assertRaises(NotImplementedError):
                getattr(p, nombre)(*args)


if __name__ == "__main__":
    unittest.main()
