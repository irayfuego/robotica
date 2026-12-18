"""Pruebas de la lógica de calibración de la base (G2) con escaneos sintéticos.

Habitación poligonal inventada (en L, con una columna) trazada por rayos con numpy y
ruido de 1 cm. Requieren numpy (en el PC no está: se saltan). Ejecutar en la Pi:
    python3 -m unittest discover -s deploy/tests -v
"""
import math
import os
import subprocess
import sys
import unittest

try:
    import numpy as np
except ImportError:  # pragma: no cover
    np = None

HERE = os.path.dirname(os.path.abspath(__file__))
SCRIPTS = os.path.join(HERE, "..", "scripts")
sys.path.insert(0, SCRIPTS)
if np is not None:
    import calibracion_logica as cl  # noqa: E402

N_RAYOS = 400

# Habitación inventada en L (6 x 4,5 m con un entrante) y una columna de 0,4 m.
_L = [(0.0, 0.0), (6.0, 0.0), (6.0, 2.5), (3.5, 2.5), (3.5, 4.5), (0.0, 4.5)]
_COLUMNA = [(4.5, 0.8), (4.9, 0.8), (4.9, 1.2), (4.5, 1.2)]


def _segmentos(poligono):
    return [(poligono[i], poligono[(i + 1) % len(poligono)]) for i in range(len(poligono))]


SEGMENTOS = _segmentos(_L) + _segmentos(_COLUMNA)


def trazar(pose, n=N_RAYOS, ruido=0.01, semilla=0, segmentos=SEGMENTOS, rango_max=10.0):
    """Rangos de un LIDAR en `pose` (x, y, th) del mundo; ángulos 0..2π en su marco."""
    rng = np.random.default_rng(semilla)
    ang = 2.0 * math.pi * np.arange(n) / n
    d = np.column_stack((np.cos(pose[2] + ang), np.sin(pose[2] + ang)))
    o = np.array(pose[:2])
    mejor = np.full(n, np.inf)
    for (a, b) in segmentos:
        a, b = np.array(a), np.array(b)
        e = b - a
        with np.errstate(divide="ignore", invalid="ignore"):
            # o + t d = a + u e  ->  [d, -e][t,u]^T = a - o
            m = a - o
            det = d[:, 0] * (-e[1]) - (-e[0]) * d[:, 1]
            t = (m[0] * (-e[1]) - (-e[0]) * m[1]) / det
            u = (d[:, 0] * m[1] - d[:, 1] * m[0]) / det
        ok = (np.abs(det) > 1e-12) & (t > 0) & (u >= 0) & (u <= 1)
        mejor = np.where(ok & (t < mejor), t, mejor)
    mejor = np.where(mejor <= rango_max, mejor + rng.normal(0, ruido, n), np.inf)
    return mejor, ang


@unittest.skipIf(np is None, "numpy no disponible (solo se ejecuta en la Pi)")
class TestICP(unittest.TestCase):
    A = (1.5, 1.0, 0.2)

    def _caso(self, rel, semilla, inicial=None):
        pa = self.A
        pb = cl.componer(pa, rel)
        ra, ang = trazar(pa, semilla=semilla)
        rb, _ = trazar(pb, semilla=semilla + 100)
        a = cl.scan_a_puntos(ra, ang)
        b = cl.scan_a_puntos(rb, ang)
        res = cl.icp_multiinicio(b, a, inicial=inicial)
        return res

    def _comprobar(self, rel, res):
        self.assertLess(math.hypot(res["dx"] - rel[0], res["dy"] - rel[1]), 0.01, res)
        self.assertLess(abs(math.degrees(cl.envolver(res["dth"] - rel[2]))), 0.3, res)
        ok, motivos = cl.validar_icp(res)
        self.assertTrue(ok, motivos)

    def test_traslacion_medio_metro(self):
        for s, rel in enumerate([(0.5, 0.0, 0.0), (-0.5, 0.0, 0.0), (0.0, 0.5, 0.0),
                                 (0.35, -0.35, 0.0)]):
            self._comprobar(rel, self._caso(rel, s))

    def test_giros_pm_03(self):
        for s, rel in enumerate([(0.0, 0.0, 0.3), (0.0, 0.0, -0.3)]):
            self._comprobar(rel, self._caso(rel, 10 + s))

    def test_combinado_con_estimacion_inicial(self):
        rel = (0.5, 0.05, -0.3)
        self._comprobar(rel, self._caso(rel, 20, inicial=(0.45, 0.0, -0.25)))

    def test_giro_grande_sin_estimacion(self):
        # El caso de un giro de 360° con factor 1,087: el residuo es ~0,55 rad.
        rel = (0.0, 0.0, 0.55)
        self._comprobar(rel, self._caso(rel, 30))

    def test_escaneo_distinto_no_es_valido(self):
        ra, ang = trazar(self.A, semilla=1)
        # Otra «habitación»: pasillo de 2 x 8 m con un par de estantes (nada que ver).
        otra = [((0.0, 0.0), (8.0, 0.0)), ((8.0, 0.0), (8.0, 2.0)), ((8.0, 2.0), (0.0, 2.0)),
                ((0.0, 2.0), (0.0, 0.0)), ((2.0, 0.0), (2.0, 0.6)), ((5.0, 2.0), (5.0, 1.2)),
                ((6.5, 0.0), (6.5, 0.9))]
        rb, _ = trazar((1.0, 1.0, 0.2), semilla=2, segmentos=otra)
        res = cl.icp_multiinicio(cl.scan_a_puntos(rb, ang), cl.scan_a_puntos(ra, ang))
        self.assertFalse(cl.validar_icp(res)[0])

    def test_pocos_puntos(self):
        res = cl.icp_2d(np.zeros((3, 2)), np.zeros((3, 2)))
        self.assertFalse(res["ok"])
        self.assertFalse(cl.validar_icp(res)[0])


@unittest.skipIf(np is None, "numpy no disponible (solo se ejecuta en la Pi)")
class TestGeometria(unittest.TestCase):
    def test_scan_a_puntos_descarta_invalidos(self):
        r = [1.0, float("inf"), float("nan"), 0.0, 20.0, 2.0]
        a = [0.0, 1.0, 2.0, 3.0, 4.0, math.pi / 2]
        p = cl.scan_a_puntos(r, a, range_min=0.1, range_max=10.0)
        self.assertEqual(len(p), 2)
        self.assertAlmostEqual(p[0, 0], 1.0)
        self.assertAlmostEqual(p[1, 1], 2.0, places=6)

    def test_componer_inversa(self):
        p = (0.3, -0.7, 1.1)
        i = cl.componer(p, cl.inversa(p))
        self.assertAlmostEqual(i[0], 0.0)
        self.assertAlmostEqual(i[1], 0.0)
        self.assertAlmostEqual(i[2], 0.0)

    def test_movimiento_base_con_laser_girado(self):
        laser = (0.0, 0.0, math.pi / 2)
        # La base avanza 0,5 en su X; en el marco del LIDAR (girado +90°) es -Y.
        p_laser = cl.movimiento_laser((0.5, 0.0, 0.0), laser)
        self.assertAlmostEqual(p_laser[0], 0.0, places=9)
        self.assertAlmostEqual(p_laser[1], -0.5, places=9)
        b = cl.movimiento_base(p_laser, laser)
        self.assertAlmostEqual(b[0], 0.5, places=9)
        self.assertAlmostEqual(b[1], 0.0, places=9)

    def test_promediar_escaneos(self):
        rng = np.random.default_rng(3)
        verdad = np.linspace(1.0, 3.0, 50)
        lista = []
        for _ in range(20):
            r = verdad + rng.normal(0, 0.01, 50)
            r[rng.random(50) < 0.05] = np.inf
            lista.append(r)
        lista[0][7] = 9.0  # un valor atípico no debe contar
        for r in lista[:15]:
            r[11] = np.inf  # válido en solo 5/20 -> se descarta el rayo
        m = cl.promediar_escaneos(lista, 0.05, 10.0)
        self.assertTrue(np.isinf(m[11]))
        self.assertLess(abs(m[7] - verdad[7]), 0.02)
        ok = np.isfinite(m)
        self.assertLess(np.abs(m[ok] - verdad[ok]).max(), 0.02)


@unittest.skipIf(np is None, "numpy no disponible (solo se ejecuta en la Pi)")
class TestFactores(unittest.TestCase):
    def test_factor_lineal_y_angular(self):
        self.assertAlmostEqual(cl.factor_lineal(0.4762, 0.5), 0.9524, places=4)
        self.assertAlmostEqual(cl.factor_angular(-2 * math.pi, -2 * math.pi * 0.92), 1 / 0.92)
        self.assertIsNone(cl.factor_lineal(0.5, 0.0))
        self.assertIsNone(cl.factor_angular(1.0, None))

    def test_deriva_lateral(self):
        self.assertAlmostEqual(cl.deriva_lateral_por_metro(0.01, 0.5), 0.02)
        self.assertAlmostEqual(cl.deriva_lateral_por_metro(-0.01, -0.5), -0.02)
        self.assertIsNone(cl.deriva_lateral_por_metro(0.0, 0.0))

    def test_resolver_2pi(self):
        # Giro a izquierdas: la odometría dice 2π, el ICP ve un residuo de +0,55 rad.
        self.assertAlmostEqual(cl.resolver_giro_completo(0.55, 2 * math.pi), 2 * math.pi + 0.55)
        # A derechas: odometría -2π, residuo -0,50 -> -2π - 0,50.
        self.assertAlmostEqual(cl.resolver_giro_completo(-0.50, -2 * math.pi),
                               -2 * math.pi - 0.50)
        # El robot se queda corto: el residuo negativo resta de la vuelta.
        self.assertAlmostEqual(cl.resolver_giro_completo(-0.30, 2 * math.pi), 2 * math.pi - 0.30)
        # Residuo cercano a ±π con odometría ambigua: gana la cercanía a la odometría.
        self.assertAlmostEqual(cl.resolver_giro_completo(3.0, 2 * math.pi + 3.2), 2 * math.pi + 3.0)
        # Sin fuente: vueltas nominales.
        self.assertAlmostEqual(cl.resolver_giro_completo(0.1, None, -1), -2 * math.pi + 0.1)

    def test_ida_vuelta(self):
        media, coherente, dif = cl.media_ida_vuelta(0.95, 0.96)
        self.assertTrue(coherente)
        self.assertAlmostEqual(media, 0.955)
        self.assertFalse(cl.media_ida_vuelta(0.95, 0.99)[1])
        self.assertFalse(cl.media_ida_vuelta(None, 0.99)[1])

    def test_recomendaciones(self):
        # Caso de la nota de 2026-07-03: 97,5 cm reales de 100 con rps_calib 4,0 -> 4,10.
        rec = cl.recomendar(0.975, None, None, 4.0, 0.14, 1.0)
        self.assertAlmostEqual(rec["rps_calib"], 4.0 / 0.975)
        self.assertAlmostEqual(rec["rps_calib"], 4.10, places=2)
        self.assertIsNone(rec["track_width"])
        self.assertIsNone(rec["gyro_scale"])
        # Caso de 2026-12-16: el IMU medía 1136,9 de 1079,8 reales con 1,053 -> 1,000.
        rec = cl.recomendar(None, None, 1079.8 / 1136.9, 4.1, 0.14, 1.053)
        self.assertAlmostEqual(rec["gyro_scale"], 1.0, places=3)
        # Sesgos del simulador: odometría de más (+5 % lineal, -8 % angular).
        rec = cl.recomendar(1 / 1.05, 1 / 0.92, None, 4.10, 0.140, 1.0)
        self.assertAlmostEqual(rec["rps_calib"], 4.10 * 1.05)
        self.assertAlmostEqual(rec["track_width"], 0.140 * (1 / 1.05) / (1 / 0.92))

    def test_recomendacion_cierra_el_lazo(self):
        # Modelo: la rueda recorre f_l veces lo ordenado y el track real es T_r.
        f_l, t_p, t_r, rps = 0.95, 0.140, 0.170, 4.1
        k_lin = f_l
        k_ang = f_l * t_p / t_r
        rec = cl.recomendar(k_lin, k_ang, None, rps, t_p, 1.0)
        # Con los parámetros nuevos: la velocidad de rueda real = ordenada y track = real.
        f_nuevo = f_l * rec["rps_calib"] / rps
        self.assertAlmostEqual(f_nuevo, 1.0)
        self.assertAlmostEqual(rec["track_width"], t_r)

    def test_validar_icp(self):
        bueno = {"ok": True, "rmse": 0.012, "inliers": 0.9}
        self.assertTrue(cl.validar_icp(bueno)[0])
        self.assertFalse(cl.validar_icp(dict(bueno, rmse=0.05))[0])
        self.assertFalse(cl.validar_icp(dict(bueno, inliers=0.3))[0])
        self.assertFalse(cl.validar_icp({"ok": False, "rmse": float("inf"), "inliers": 0.0})[0])


@unittest.skipIf(np is None, "numpy no disponible (solo se ejecuta en la Pi)")
class TestPrecondiciones(unittest.TestCase):
    def _scan(self, pose, laser=(0.0, 0.0, 0.0)):
        # El LIDAR está girado `laser[2]` respecto a la base: su marco gira con ella.
        r, ang = trazar((pose[0], pose[1], pose[2] + laser[2]), semilla=5)
        return r, ang

    def test_ok_en_la_habitacion(self):
        # Mirando al este desde (1,2; 1,0): pared a 4,8 m (fuera de 3,0) -> no vale;
        # mirando al norte (+Y) desde (1,0; 1,0): pared en y=4,5 -> 3,5 (fuera) ...
        # Desde (1,0; 2,2) mirando al norte: pared a 2,3 m -> vale.
        r, ang = self._scan((1.0, 2.2, math.pi / 2))
        ok, msgs, datos = cl.comprobar_precondiciones(r, ang, range_min=0.05, range_max=10.0)
        self.assertTrue(ok, msgs)
        self.assertAlmostEqual(datos["frente_mediana"], 2.3, delta=0.05)

    def test_con_lidar_girado(self):
        laser = (0.0, 0.0, math.pi / 2)
        r, ang = self._scan((1.0, 2.2, math.pi / 2), laser)
        ok, msgs, datos = cl.comprobar_precondiciones(r, ang, laser=laser,
                                                      range_min=0.05, range_max=10.0)
        self.assertTrue(ok, msgs)
        self.assertAlmostEqual(datos["frente_mediana"], 2.3, delta=0.05)
        # Con la geometría equivocada (sin declarar el giro) miraría a otro sitio.
        _, _, datos2 = cl.comprobar_precondiciones(r, ang, range_min=0.05, range_max=10.0)
        self.assertNotAlmostEqual(datos2["frente_mediana"], 2.3, delta=0.2)

    def test_pegado_a_la_pared(self):
        r, ang = self._scan((0.25, 2.2, math.pi / 2))
        # Pared oeste a 0,25 m < 0,35 m.
        ok, msgs, _ = cl.comprobar_precondiciones(r, ang, range_min=0.05, range_max=10.0)
        self.assertFalse(ok)
        self.assertTrue(any("hueco" in m for m in msgs), msgs)

    def test_sin_obstaculo_delante(self):
        r, ang = self._scan((1.0, 0.8, 0.0))   # al este: pared a 5 m
        ok, msgs, _ = cl.comprobar_precondiciones(r, ang, range_min=0.05, range_max=10.0)
        self.assertFalse(ok)
        self.assertTrue(any("fuera de" in m for m in msgs), msgs)

    def test_obstaculo_demasiado_cerca_para_avanzar(self):
        # Pared delante a 0,7 m: dentro de 0,6–3,0 pero avanzar 0,5 m deja 0,2 m.
        r, ang = self._scan((1.0, 3.8, math.pi / 2))
        ok, msgs, datos = cl.comprobar_precondiciones(r, ang, range_min=0.05, range_max=10.0)
        self.assertFalse(ok)
        self.assertTrue(any("dejaría" in m for m in msgs), msgs)

    def test_escaneo_vacio(self):
        n = 100
        ok, msgs, _ = cl.comprobar_precondiciones(np.full(n, np.inf),
                                                  np.linspace(0, 6.28, n))
        self.assertFalse(ok)
        self.assertIn("escaneo no válido", msgs[0])

    def test_hay_obstaculo_cerca(self):
        ang = 2 * math.pi * np.arange(100) / 100
        r = np.full(100, 2.0)
        self.assertFalse(cl.hay_obstaculo_cerca(r, ang, 0.30))
        r[0] = r[1] = 0.25   # delante (ángulo 0 = +X de la base)
        self.assertTrue(cl.hay_obstaculo_cerca(r, ang, 0.30))
        r[0] = 2.0           # un solo rayo suelto no basta
        self.assertFalse(cl.hay_obstaculo_cerca(r, ang, 0.30))


class TestCLIModoReal(unittest.TestCase):
    """Sin --sim el nodo sale con código 3 sin necesitar ROS ni numpy."""

    def test_sin_sim_codigo_3(self):
        env = dict(os.environ, PYTHONIOENCODING="utf-8")
        r = subprocess.run([sys.executable, os.path.join(SCRIPTS, "calibrar_base.py")],
                           capture_output=True, text=True, encoding="utf-8", env=env, timeout=30)
        self.assertEqual(r.returncode, 3, r.stderr + r.stdout)
        self.assertIn("Modo real pendiente: 2WD montado, cadena a motores (B2) y Víctor presente",
                      r.stderr + r.stdout)

    def test_sim_exige_dominio_distinto_de_0(self):
        if np is None:
            self.skipTest("numpy no disponible")
        env = dict(os.environ, PYTHONIOENCODING="utf-8")
        env["ROS_DOMAIN_ID"] = "0"
        r = subprocess.run([sys.executable, os.path.join(SCRIPTS, "calibrar_base.py"), "--sim"],
                           capture_output=True, text=True, encoding="utf-8", env=env, timeout=30)
        self.assertNotEqual(r.returncode, 0)
        self.assertIn("ROS_DOMAIN_ID", r.stderr + r.stdout)


if __name__ == "__main__":
    unittest.main()
