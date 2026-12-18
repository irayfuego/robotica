import sys
from pathlib import Path as _P
sys.path.insert(0, str(_P(__file__).resolve().parent.parent / "scripts"))
import math
import unittest
try:
    import numpy as np
    from comparar_mapas import MapaCuadricula
    from correcciones_mapa import candidato
except ImportError:      # en el PC no hay numpy
    np = None


def mapa(occ):
    return MapaCuadricula(occ.copy(), ~occ.copy(), .05, (0., 0.))


@unittest.skipUnless(np is not None, "numpy no disponible")
class Correcciones(unittest.TestCase):
    def setUp(self):
        rng = np.random.default_rng(42)
        self.o = np.zeros((100, 100), dtype=bool)
        for _ in range(35):
            r, c = rng.integers(10, 85, 2)
            self.o[r:r+2, c:c+5] = True

    def test_identidad_y_borrado(self):
        e = self.o.copy()
        e[30, 30] = True
        r, c = np.argwhere(self.o)[0]
        e[r, c] = False
        out, audit = candidato(mapa(self.o), mapa(e), mapa(self.o))
        np.testing.assert_array_equal(out.ocupado, e)
        self.assertEqual(len(audit["cambios"]), 2)

    def test_traslacion(self):
        mov = np.roll(self.o, 4, axis=1)
        e = self.o.copy()
        e[40, 40] = True
        out, audit = candidato(mapa(self.o), mapa(e), mapa(mov))
        self.assertTrue(out.ocupado[40, 44])
        self.assertAlmostEqual(audit["registro"]["dx_m"], -.2)

    def test_rotacion(self):
        yy, xx = np.indices(self.o.shape)
        a = math.radians(3)
        c, s = math.cos(a), math.sin(a)
        # Nuevo girado -3 grados respecto a referencia.
        x, y = xx - 49.5, yy - 49.5
        srcx = np.rint(49.5 + c*x - s*y).astype(int)
        srcy = np.rint(49.5 + s*x + c*y).astype(int)
        mov = self.o[np.clip(srcy, 0, 99), np.clip(srcx, 0, 99)]
        e = self.o.copy()
        e[40, 40] = True
        out, audit = candidato(mapa(self.o), mapa(e), mapa(mov))
        self.assertEqual(len(audit["cambios"]), 1)
        self.assertNotEqual(audit["registro"]["grados"], 0)

    def test_no_comparable(self):
        m = mapa(self.o)
        m.res = .1
        with self.assertRaises(ValueError):
            candidato(mapa(self.o), mapa(self.o), m)

    def test_no_modifica_original(self):
        m = mapa(self.o)
        e = self.o.copy()
        e[40,40] = True
        candidato(m, mapa(e), m)
        np.testing.assert_array_equal(m.ocupado, self.o)


if __name__ == "__main__":
    unittest.main()
