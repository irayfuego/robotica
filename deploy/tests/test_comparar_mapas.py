"""Pruebas del comparador de calidad de mapas (F2) con mapas sinteticos inventados.

Requieren numpy (en el PC no esta: toda la clase se salta). Ejecutar en la Pi:
    python3 -m unittest discover -s deploy/tests -v
"""
import json
import math
import os
import shutil
import subprocess
import sys
import tempfile
import time
import unittest

try:
    import numpy as np
except ImportError:  # pragma: no cover
    np = None

HERE = os.path.dirname(os.path.abspath(__file__))
SCRIPTS = os.path.join(HERE, "..", "scripts")
sys.path.insert(0, SCRIPTS)
if np is not None:
    import comparar_mapas as cm  # noqa: E402

GROSOR = 0.10


def hacer_mapa(res, origen, ancho_m, alto_m, habitaciones, muebles=(), extra_ocupado=()):
    """Rejilla sintetica -> (ocupado, libre) con fila 0 = y minima.

    habitaciones: (x0, y0, x1, y1, giro_grados, (cx, cy)); paredes de GROSOR m sobre el borde.
    muebles: rectangulos (x0, y0, x1, y1) ocupados.
    extra_ocupado: segmentos axiales (x0, y0, x1, y1) ocupados con 1 celda de grosor.
    """
    w, h = int(round(ancho_m / res)), int(round(alto_m / res))
    xs = origen[0] + (np.arange(w) + 0.5) * res
    ys = origen[1] + (np.arange(h) + 0.5) * res
    X, Y = np.meshgrid(xs, ys)
    occ = np.zeros((h, w), dtype=bool)
    lib = np.zeros((h, w), dtype=bool)
    for (x0, y0, x1, y1, giro, centro) in habitaciones:
        a = math.radians(-giro)
        cx, cy = centro
        xr = cx + math.cos(a) * (X - cx) - math.sin(a) * (Y - cy)
        yr = cy + math.sin(a) * (X - cx) + math.cos(a) * (Y - cy)
        t = GROSOR / 2
        fuera = (xr >= x0 - t) & (xr <= x1 + t) & (yr >= y0 - t) & (yr <= y1 + t)
        dentro = (xr > x0 + t) & (xr < x1 - t) & (yr > y0 + t) & (yr < y1 - t)
        lib |= dentro
        occ |= fuera & ~dentro
    lib &= ~occ
    for (x0, y0, x1, y1) in list(muebles) + list(extra_ocupado):
        m = (X >= x0) & (X <= x1) & (Y >= y0) & (Y <= y1)
        occ |= m
        lib &= ~m
    return occ, lib


def escribir_mapa(carpeta, nombre, occ, lib, res, origen):
    img = np.full(occ.shape, 205, dtype=np.uint8)
    img[lib] = 254
    img[occ] = 0
    img = img[::-1]
    h, w = img.shape
    with open(os.path.join(carpeta, nombre + ".pgm"), "wb") as f:
        f.write(b"P5\n%d %d\n255\n" % (w, h))
        f.write(img.tobytes())
    with open(os.path.join(carpeta, nombre + ".yaml"), "w", newline="\n") as f:
        f.write("image: %s.pgm\nmode: trinary\nresolution: %s\norigin: [%s, %s, 0.0]\n"
                "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n"
                % (nombre, repr(res), repr(origen[0]), repr(origen[1])))
    return os.path.join(carpeta, nombre + ".yaml")


def desplazar(habitaciones, dx, dy):
    return [(x0 + dx, y0 + dy, x1 + dx, y1 + dy, g, (c[0] + dx, c[1] + dy))
            for (x0, y0, x1, y1, g, c) in habitaciones]


CASA = [(0.0, 0.0, 6.0, 8.0, 0.0, (0, 0)), (6.0, 0.0, 12.0, 8.0, 0.0, (0, 0))]


@unittest.skipUnless(np is not None, "numpy no disponible")
class TestCompararMapas(unittest.TestCase):
    RES = 0.05
    ORIGEN = (-1.0, -1.0)

    def setUp(self):
        self.tmp = tempfile.mkdtemp(prefix="cmp_")
        self.addCleanup(shutil.rmtree, self.tmp, True)
        self.n = 0

    def guardar(self, habitaciones, origen=None, res=None, ancho=14.0, alto=10.0, **kw):
        res = res or self.RES
        origen = origen or self.ORIGEN
        occ, lib = hacer_mapa(res, origen, ancho, alto, habitaciones, **kw)
        self.n += 1
        return escribir_mapa(self.tmp, "m%d" % self.n, occ, lib, res, origen)

    def comparar(self, ref, nuevo):
        return cm.comparar_rutas(ref, nuevo)

    def test_identicos_pasa(self):
        a = self.guardar(CASA[:1])
        b = self.guardar(CASA[:1])
        r = self.comparar(a, b)
        self.assertEqual(r["veredicto"], "PASA", r)
        self.assertEqual(r["motivos"], [])
        self.assertAlmostEqual(r["metricas"]["paredes_ref_recuperadas"], 1.0)
        self.assertEqual(r["metricas"]["n_posibles_duplicados"], 0)
        self.assertEqual(r["metricas"]["m2_nuevos"], 0.0)

    def test_expansion_pasa(self):
        a = self.guardar(CASA[:1])
        b = self.guardar(CASA)
        r = self.comparar(a, b)
        self.assertEqual(r["veredicto"], "PASA", r)
        self.assertGreater(r["metricas"]["m2_nuevos"], 20.0)

    def test_silla_pasa(self):
        a = self.guardar(CASA[:1])
        b = self.guardar(CASA[:1], muebles=[(2.85, 3.85, 3.15, 4.15)])
        r = self.comparar(a, b)
        self.assertEqual(r["veredicto"], "PASA", r)
        self.assertGreater(r["metricas"]["ocupado_en_libre_m2"], 0.0)
        self.assertEqual(r["metricas"]["n_posibles_duplicados"], 0)

    def test_mueble_junto_a_pared_pasa(self):
        # Silla de 0,4 x 0,4 m a 0,2 m de la pared: en la banda de duplicado, pero corta.
        a = self.guardar(CASA[:1])
        b = self.guardar(CASA[:1], muebles=[(0.25, 3.0, 0.65, 3.4)])
        r = self.comparar(a, b)
        self.assertEqual(r["veredicto"], "PASA", r)
        self.assertEqual(r["metricas"]["n_posibles_duplicados"], 0)

    def test_desplazado_falla(self):
        a = self.guardar(CASA)
        b = self.guardar(desplazar(CASA, 0.25, 0.0))
        r = self.comparar(a, b)
        self.assertEqual(r["veredicto"], "FALLA", r)
        self.assertTrue(any("desplazado" in m for m in r["motivos"]), r["motivos"])
        d = r["metricas"]["desplazamiento"]
        # el encaje tiene una celda de ambiguedad (paredes de 2 celdas)
        self.assertTrue(0.19 < abs(d["dx_m"]) <= 0.30 + 1e-9, d)

    def test_pared_duplicada_falla(self):
        a = self.guardar(CASA[:1])
        # pared paralela a 0,3 m de la pared de x=6 (hacia dentro), 1,5 m de largo
        b = self.guardar(CASA[:1], extra_ocupado=[(5.65, 2.0, 5.75, 3.5)])
        r = self.comparar(a, b)
        self.assertEqual(r["veredicto"], "FALLA", r)
        self.assertEqual(r["metricas"]["n_posibles_duplicados"], 1)
        dup = r["metricas"]["posibles_duplicados"][0]
        self.assertAlmostEqual(dup["x"], 5.70, delta=0.1)
        self.assertAlmostEqual(dup["y"], 2.75, delta=0.1)
        self.assertTrue(any("duplicada" in m for m in r["motivos"]), r["motivos"])

    def test_media_casa_girada_falla(self):
        a = self.guardar(CASA)
        giradas = [CASA[0], (6.0, 0.0, 12.0, 8.0, 4.0, (6.0, 0.0))]
        b = self.guardar(giradas)
        r = self.comparar(a, b)
        self.assertEqual(r["veredicto"], "FALLA", r)
        self.assertTrue(r["motivos"])

    def test_resoluciones_distintas(self):
        a = self.guardar(CASA[:1])
        b = self.guardar(CASA[:1], res=0.04)
        r = self.comparar(a, b)
        self.assertEqual(r["veredicto"], "NO_COMPARABLE", r)

    def test_sin_zona_comun(self):
        a = self.guardar(CASA[:1])
        lejos = [(20.0, 20.0, 26.0, 28.0, 0.0, (0, 0))]
        b = self.guardar(lejos, origen=(19.0, 19.0))
        r = self.comparar(a, b)
        self.assertEqual(r["veredicto"], "NO_COMPARABLE", r)
        self.assertEqual(r["metricas"]["zona_comun_m2"], 0.0)

    def test_origen_fraccionario_pasa(self):
        # origenes que difieren en menos de media celda: se alinea por redondeo
        a = self.guardar(CASA)
        b = self.guardar(CASA, origen=(self.ORIGEN[0] + 0.01, self.ORIGEN[1] - 0.012))
        self.assertEqual(self.comparar(a, b)["veredicto"], "PASA")

    def test_desconocido_205(self):
        a = self.guardar(CASA[:1])   # yaml con free_thresh 0.25 y desconocido = 205
        self.assertFalse(cm.cargar_mapa(a).libre[0, 0])
        self.assertTrue(cm.cargar_mapa(a, desconocido_205=False).libre[0, 0])

    def test_negate_y_lectura(self):
        a = self.guardar(CASA[:1])
        with open(a, encoding="utf-8") as f:
            txt = f.read().replace("negate: 0", "negate: 1")
        # con negate=1 los valores se interpretan al reves: lo ocupado pasa a ser libre
        with open(a, "w", newline="\n") as f:
            f.write(txt)
        m = cm.cargar_mapa(a)
        self.assertEqual(m.ocupado.shape, m.libre.shape)
        self.assertFalse((m.ocupado & m.libre).any())
        self.assertTrue(m.libre.sum() > 0)

    def test_cli_json_codigos(self):
        a = self.guardar(CASA)
        b = self.guardar(CASA)
        c = self.guardar(desplazar(CASA, 0.25, 0.0))
        script = os.path.join(SCRIPTS, "comparar_mapas.py")

        def correr(*args):
            p = subprocess.run([sys.executable, script] + list(args),
                               stdout=subprocess.PIPE, stderr=subprocess.PIPE)
            return p.returncode, p.stdout.decode("utf-8")

        rc, out = correr(a, b, "--json")
        self.assertEqual(rc, 0, out)
        self.assertEqual(json.loads(out)["veredicto"], "PASA")
        rc, out = correr(a, c, "--json")
        self.assertEqual(rc, 1, out)
        self.assertEqual(json.loads(out)["veredicto"], "FALLA")
        rc, out = correr(a, os.path.join(self.tmp, "no_existe.yaml"), "--json")
        self.assertEqual(rc, 2, out)
        rc, out = correr(a, c)  # salida legible
        self.assertEqual(rc, 1)
        self.assertIn("FALLA", out)

    def test_png(self):
        try:
            import PIL  # noqa: F401
        except ImportError:
            self.skipTest("PIL no disponible")
        a = self.guardar(CASA[:1])
        b = self.guardar(CASA, muebles=[(2.85, 3.85, 3.15, 4.15)])
        png = os.path.join(self.tmp, "dif.png")
        self.assertTrue(cm.generar_png(cm.cargar_mapa(a), cm.cargar_mapa(b), png))
        self.assertGreater(os.path.getsize(png), 100)

    def test_rendimiento_400x400(self):
        # 20 m x 20 m a 0,05 m = 400x400 celdas
        casa = [(0.0, 0.0, 6.0, 8.0, 0.0, (0, 0)), (6.0, 0.0, 12.0, 8.0, 0.0, (0, 0)),
                (0.0, 8.0, 12.0, 18.0, 0.0, (0, 0))]
        a = self.guardar(casa, origen=(-1.0, -1.0), ancho=20.0, alto=20.0)
        b = self.guardar(casa, origen=(-1.0, -1.0), ancho=20.0, alto=20.0,
                         muebles=[(2.85, 3.85, 3.15, 4.15)])
        ref, nuevo = cm.cargar_mapa(a), cm.cargar_mapa(b)
        self.assertEqual(ref.ocupado.shape, (400, 400))
        t0 = time.time()
        r = cm.comparar(ref, nuevo)
        dt = time.time() - t0
        print("\n[rendimiento 400x400] comparar: %.2f s" % dt)
        self.assertEqual(r["veredicto"], "PASA", r)
        self.assertLess(dt, 5.0)


if __name__ == "__main__":
    unittest.main()
