"""Tests de GyroBias (Python puro, sin ROS). Ejecutar con:
    python -I -m unittest discover -s src/rrc_lite_ros2/test
"""
import os
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from rrc_lite_ros2.gyro_bias import GyroBias  # noqa: E402

DT = 0.02
B = (0.3, -0.2, 0.24)


def run(gb, t_from, t_to, g=B, moving=False):
    t = t_from
    while t < t_to - 1e-9:
        gb.update(t, g, moving)
        t += DT
    return t


class TestGyroBias(unittest.TestCase):
    def test_warmup_ignorado(self):
        gb = GyroBias()
        run(gb, 0.0, 2.0, g=(50.0, 50.0, 50.0))   # basura durante el calentamiento
        run(gb, 2.0, 5.5)
        self.assertTrue(gb.initialized)
        for i in range(3):
            self.assertAlmostEqual(gb.bias[i], B[i], places=6)

    def test_sin_estimacion_bias_cero(self):
        gb = GyroBias()
        run(gb, 0.0, 4.0)
        self.assertFalse(gb.initialized)
        self.assertEqual(gb.bias, (0.0, 0.0, 0.0))

    def test_media_inicial(self):
        gb = GyroBias()
        run(gb, 0.0, 6.0)
        self.assertTrue(gb.initialized)
        for i in range(3):
            self.assertAlmostEqual(gb.bias[i], B[i], places=6)

    def test_ema_converge(self):
        gb = GyroBias()
        t = run(gb, 0.0, 6.0)
        nuevo = (B[0] + 0.5, B[1], B[2] - 0.4)
        run(gb, t, t + 100.0, g=nuevo)
        for i in range(3):
            self.assertAlmostEqual(gb.bias[i], nuevo[i], delta=0.01)

    def test_sin_actualizar_en_movimiento(self):
        gb = GyroBias()
        t = run(gb, 0.0, 6.0)
        antes = gb.bias
        t = run(gb, t, t + 30.0, g=(B[0] + 0.5, B[1], B[2]), moving=True)
        self.assertEqual(gb.bias, antes)

    def test_sin_actualizar_tras_orden(self):
        gb = GyroBias(still_s=1.0)
        t = run(gb, 0.0, 6.0)
        antes = gb.bias
        gb.update(t, B, True)
        # justo después de la orden, menos de still_s: no actualiza
        run(gb, t + DT, t + 0.95, g=(B[0] + 0.5, B[1], B[2]))
        self.assertEqual(gb.bias, antes)
        # pasado still_s sí actualiza
        run(gb, t + 0.95, t + 5.0, g=(B[0] + 0.5, B[1], B[2]))
        self.assertGreater(gb.bias[0], antes[0] + 0.01)

    def test_rechazo_outliers(self):
        gb = GyroBias(max_dev_dps=1.0)
        t = run(gb, 0.0, 6.0)
        antes = gb.bias
        run(gb, t, t + 10.0, g=(B[0], B[1], B[2] + 5.0))  # giro a mano
        self.assertEqual(gb.bias, antes)

    def test_auto_false_bias_cero(self):
        gb = GyroBias(auto=False)
        run(gb, 0.0, 20.0)
        self.assertFalse(gb.initialized)
        self.assertEqual(gb.bias, (0.0, 0.0, 0.0))

    def test_orden_reinicia_ventana_inicial(self):
        gb = GyroBias()
        run(gb, 0.0, 3.5)                # 1.5 s de ventana
        gb.update(3.5, (9.0, 9.0, 9.0), True)
        t = run(gb, 3.52, 5.0)           # aún dentro de still_s / ventana nueva
        self.assertFalse(gb.initialized)
        run(gb, t, 10.0)
        self.assertTrue(gb.initialized)
        for i in range(3):
            self.assertAlmostEqual(gb.bias[i], B[i], places=6)


if __name__ == '__main__':
    unittest.main()
