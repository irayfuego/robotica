"""Pruebas de sim_mundo (logica pura; sin rclpy)."""
import math
import os
import sys
import tempfile
import time
import unittest

import numpy as np

try:
    from robotica_bringup import sim_mundo as sm
except ImportError:
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import sim_mundo as sm  # noqa: E402

_AQUI = os.path.dirname(os.path.abspath(__file__))
_CANDIDATOS = [os.path.join(_AQUI, '..', 'config', 'mundos'),
               os.path.join(_AQUI, 'mundos'),
               os.path.join(_AQUI, '..', 'mundos')]
DIR_MUNDOS = next((c for c in _CANDIDATOS if os.path.isdir(c)), _CANDIDATOS[0])


def habitacion(rectangulos=None, inicio=(1.0, 2.0, 0.0)):
    return sm.Mundo.desde_dict({
        'tipo': 'segmentos',
        'segmentos': sm.rect_a_segmentos(0.0, 0.0, 4.0, 4.0),
        'rectangulos': rectangulos or [],
        'inicio': list(inicio)})


def celda(libre, origen, res, x, y):
    i = int(math.floor((y - origen[1]) / res))
    j = int(math.floor((x - origen[0]) / res))
    if not (0 <= i < libre.shape[0] and 0 <= j < libre.shape[1]):
        return False
    return bool(libre[i, j])


class TestTrazado(unittest.TestCase):
    def test_distancias_exactas(self):
        m = habitacion()
        d = m.trazar(1.0, 2.0, 0.0, n_rayos=400, rango_max=10.0)
        self.assertEqual(d.shape, (400,))
        self.assertAlmostEqual(d[0], 3.0, places=9)      # +x
        self.assertAlmostEqual(d[100], 2.0, places=9)    # +y (n/4)
        self.assertAlmostEqual(d[200], 1.0, places=9)    # -x
        self.assertAlmostEqual(d[300], 2.0, places=9)    # -y

    def test_yaw_gira_los_rayos(self):
        m = habitacion()
        d = m.trazar(1.0, 2.0, math.pi / 2, n_rayos=400)
        self.assertAlmostEqual(d[0], 2.0, places=9)      # rayo 0 mira a +y

    def test_mueble_bloquea(self):
        m = habitacion([[2.0, 1.5, 2.5, 2.5]])
        d = m.trazar(1.0, 2.0, 0.0, 400, 10.0)
        self.assertAlmostEqual(d[0], 1.0, places=9)
        # un rayo por encima del mueble sigue llegando a la pared este
        d2 = m.trazar(1.0, 3.0, 0.0, 400, 10.0)
        self.assertAlmostEqual(d2[0], 3.0, places=9)

    def test_rango_max_da_inf(self):
        m = habitacion()
        d = m.trazar(1.0, 2.0, 0.0, 400, 2.5)
        self.assertTrue(np.isinf(d[0]))                  # 3.0 > 2.5
        self.assertAlmostEqual(d[200], 1.0, places=9)


class TestChoca(unittest.TestCase):
    def test_choca(self):
        m = habitacion([[2.0, 1.5, 2.5, 2.5]])
        self.assertFalse(m.choca(1.0, 2.0, 0.2))
        self.assertTrue(m.choca(0.1, 2.0, 0.2))          # junto a la pared
        self.assertTrue(m.choca(-1.0, 2.0, 0.2))         # fuera del mundo
        self.assertTrue(m.choca(2.25, 2.0, 0.2))         # dentro del mueble
        self.assertTrue(m.choca(2.6, 2.0, 0.2))          # rozando el mueble
        self.assertFalse(m.choca(3.0, 2.0, 0.2))


class TestMundosYaml(unittest.TestCase):
    def test_cargan_y_inicio_libre(self):
        for nombre in ('dos_habitaciones', 'piso_inventado'):
            m = sm.Mundo.desde_yaml(os.path.join(DIR_MUNDOS, nombre + '.yaml'))
            self.assertFalse(m.choca(m.inicio[0], m.inicio[1], 0.20), nombre)
            area = m.area_libre(0.05)
            print('  area libre %s: %.1f m2' % (nombre, area))
            self.assertGreater(area, 10.0, nombre)

    def test_piso_area(self):
        m = sm.Mundo.desde_yaml(os.path.join(DIR_MUNDOS, 'piso_inventado.yaml'))
        self.assertGreater(m.area_libre(0.05), 45.0)

    def test_piso_hueco_estrecho(self):
        m = sm.Mundo.desde_yaml(os.path.join(DIR_MUNDOS, 'piso_inventado.yaml'))
        self.assertTrue(m.choca(2.8, 6.8, 0.22))         # no cabe un robot de radio 0,20 + margen
        self.assertFalse(m.choca(1.5, 5.4, 0.2))         # el salon si es transitable

    def test_trazado_piso_rapido(self):
        m = sm.Mundo.desde_yaml(os.path.join(DIR_MUNDOS, 'piso_inventado.yaml'))
        m.trazar(5.5, 4.0, 0.0, 400, 10.0)
        t0 = time.perf_counter()
        n = 20
        for _ in range(n):
            m.trazar(5.5, 4.0, 0.3, 400, 10.0)
        ms = (time.perf_counter() - t0) / n * 1000.0
        print('  trazar piso 400 rayos: %.2f ms' % ms)
        self.assertLess(ms, 30.0)


class TestMapa(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        d = self.tmp.name
        n = 20
        img = np.full((n, n), 254, dtype=np.uint8)
        img[0, :] = img[-1, :] = 0
        img[:, 0] = img[:, -1] = 0
        img[8:12, 14] = 128                              # desconocido: y 0.9..1.2, x 1.4..1.5
        with open(os.path.join(d, 'm.pgm'), 'wb') as f:
            f.write(b'P5\n# comentario\n20 20\n255\n' + img.tobytes())
        with open(os.path.join(d, 'm.yaml'), 'w') as f:
            f.write('image: m.pgm\nresolution: 0.1\norigin: [0.0, 0.0, 0.0]\n'
                    'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')
        with open(os.path.join(d, 'mundo.yaml'), 'w') as f:
            f.write('tipo: mapa\nmapa: m.yaml\ninicio: [1.0, 0.5, 0.0]\n')
        self.m = sm.Mundo.desde_yaml(os.path.join(d, 'mundo.yaml'))

    def tearDown(self):
        self.tmp.cleanup()

    def test_trazado(self):
        d = self.m.trazar(1.0, 1.0, 0.0, 400, 10.0)
        self.assertAlmostEqual(d[0], 0.4, delta=0.06)    # llega al bloque desconocido
        self.assertAlmostEqual(d[200], 0.9, delta=0.06)  # pared oeste (x=0.1)
        self.assertAlmostEqual(d[100], 0.9, delta=0.06)  # pared norte (y=1.9)

    def test_rango(self):
        d = self.m.trazar(1.0, 1.0, 0.0, 400, 0.3)
        self.assertTrue(np.isinf(d[0]))

    def test_choca(self):
        self.assertFalse(self.m.choca(1.0, 0.5, 0.2))
        self.assertTrue(self.m.choca(1.3, 1.0, 0.2))     # cerca del desconocido
        self.assertTrue(self.m.choca(0.15, 1.0, 0.1))    # pared
        self.assertTrue(self.m.choca(-1.0, 1.0, 0.1))    # fuera del mapa

    def test_rejilla(self):
        libre, org = self.m.rejilla_verdad(0.05)
        self.assertTrue(celda(libre, org, 0.05, 1.0, 0.5))
        self.assertFalse(celda(libre, org, 0.05, 1.45, 1.0))   # bloque desconocido
        self.assertFalse(celda(libre, org, 0.05, 0.05, 1.0))   # pared
        area = libre.sum() * 0.05 ** 2
        self.assertTrue(3.0 < area < 3.3, area)                # 1.8 x 1.8 menos el bloque


class TestRejillaYCobertura(unittest.TestCase):
    def setUp(self):
        self.m = habitacion([[2.0, 1.5, 2.5, 2.5]])
        self.res = 0.05
        self.libre, self.org = self.m.rejilla_verdad(self.res)

    def test_excluye_mueble_y_exterior(self):
        self.assertTrue(celda(self.libre, self.org, self.res, 1.0, 2.0))
        self.assertFalse(celda(self.libre, self.org, self.res, 2.25, 2.0))   # dentro del mueble
        self.assertFalse(celda(self.libre, self.org, self.res, -0.5, 2.0))   # exterior
        self.assertFalse(celda(self.libre, self.org, self.res, 5.0, 5.0))    # exterior lejano
        area = self.libre.sum() * self.res ** 2
        self.assertTrue(14.5 < area < 16.0, area)

    def _grid_perfecto(self, pose):
        x0, y0, yaw0 = pose
        rm, ancho, alto = 0.025, 480, 480
        ox = oy = -6.0
        c, s = math.cos(yaw0), math.sin(yaw0)
        mx = ox + (np.arange(ancho) + 0.5) * rm
        my = oy + (np.arange(alto) + 0.5) * rm
        MX, MY = np.meshgrid(mx, my)
        wx = x0 + c * MX - s * MY
        wy = y0 + s * MX + c * MY
        j = np.floor((wx - self.org[0]) / self.res).astype(int)
        i = np.floor((wy - self.org[1]) / self.res).astype(int)
        dentro = (j >= 0) & (j < self.libre.shape[1]) & (i >= 0) & (i < self.libre.shape[0])
        es_libre = dentro & self.libre[np.clip(i, 0, self.libre.shape[0] - 1),
                                       np.clip(j, 0, self.libre.shape[1] - 1)]
        data = np.where(es_libre, 0, np.where(dentro, 100, -1)).astype(np.int8)
        return data, ancho, alto, rm, ox, oy

    def test_cobertura_perfecta_y_nula(self):
        pose = (1.0, 0.5, math.radians(30.0))
        data, ancho, alto, rm, ox, oy = self._grid_perfecto(pose)
        r = self.m.cobertura(data.ravel().tolist(), ancho, alto, rm, ox, oy, pose)
        self.assertGreater(r['libre_total'], 5000)
        self.assertGreaterEqual(r['porcentaje'], 99.9)
        r0 = self.m.cobertura(np.full(ancho * alto, -1, dtype=np.int8), ancho, alto, rm, ox, oy, pose)
        self.assertLess(r0['porcentaje'], 0.1)
        self.assertEqual(r0['libre_total'], r['libre_total'])


class TestBase(unittest.TestCase):
    def test_aceleracion_limitada(self):
        b = sm.BaseDiferencial(max_v=0.25, max_w=1.5, acc_v=0.5, acc_w=2.0, timeout=0.5)
        b.orden(0.25, 1.0, 0.0)
        v, w = b.paso(0.1, 0.0)
        self.assertAlmostEqual(v, 0.05)
        self.assertAlmostEqual(w, 0.2)
        v, w = b.paso(0.1, 0.1)
        self.assertAlmostEqual(v, 0.10)
        self.assertAlmostEqual(w, 0.4)

    def test_recorte(self):
        b = sm.BaseDiferencial()
        b.orden(5.0, -9.0, 0.0)
        for k in range(100):
            v, w = b.paso(0.1, 0.0)
        self.assertAlmostEqual(v, 0.25)
        self.assertAlmostEqual(w, -1.5)
        b.orden(-5.0, 0.0, 1.0)
        for k in range(100):
            v, w = b.paso(0.1, 1.0)
        self.assertAlmostEqual(v, -0.25)

    def test_timeout_a_cero(self):
        b = sm.BaseDiferencial(acc_v=0.5, acc_w=2.0, timeout=0.5)
        b.orden(0.25, 1.0, 0.0)
        for k in range(20):
            b.paso(0.1, 0.01 * k)
        self.assertAlmostEqual(b.v, 0.25)
        v, w = b.paso(0.1, 0.8)                          # orden caducada: baja con rampa
        self.assertAlmostEqual(v, 0.20)
        for k in range(30):
            v, w = b.paso(0.1, 1.0 + 0.1 * k)
        self.assertEqual((v, w), (0.0, 0.0))

    def test_sin_orden_no_se_mueve(self):
        b = sm.BaseDiferencial()
        self.assertEqual(b.paso(0.1, 100.0), (0.0, 0.0))


class TestIntegrar(unittest.TestCase):
    def test_recta(self):
        x, y, th = sm.integrar(0.0, 0.0, 0.0, 1.0, 0.0, 2.0)
        self.assertAlmostEqual(x, 2.0)
        self.assertAlmostEqual(y, 0.0)
        self.assertAlmostEqual(th, 0.0)
        x, y, th = sm.integrar(1.0, 1.0, math.pi / 2, 0.5, 0.0, 2.0)
        self.assertAlmostEqual(x, 1.0)
        self.assertAlmostEqual(y, 2.0)

    def test_giro_en_el_sitio(self):
        x, y, th = sm.integrar(1.0, 2.0, 0.0, 0.0, math.pi / 2, 1.0)
        self.assertAlmostEqual(x, 1.0)
        self.assertAlmostEqual(y, 2.0)
        self.assertAlmostEqual(th, math.pi / 2)

    def test_arco_cuarto_de_circunferencia(self):
        x, y, th = sm.integrar(0.0, 0.0, 0.0, 1.0, 1.0, math.pi / 2)
        self.assertAlmostEqual(x, 1.0)
        self.assertAlmostEqual(y, 1.0)
        self.assertAlmostEqual(th, math.pi / 2)

    def test_arco_equivale_a_pasos_pequenos(self):
        a = sm.integrar(0.0, 0.0, 0.3, 0.2, 0.7, 2.0)
        x = (0.0, 0.0, 0.3)
        for _ in range(2000):
            x = sm.integrar(*x, 0.2, 0.7, 0.001)
        for u, v in zip(a, x):
            self.assertAlmostEqual(u, v, places=9)


if __name__ == '__main__':
    unittest.main()
