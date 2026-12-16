"""Habitación rectangular, IMU sintética y restricciones de entrada."""
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robotica_bringup.lidar_deskew import Mount, NeedImu, reproject, timing, yaw_deltas


def pared(x, y, angle):
    u, v = math.cos(angle), math.sin(angle)
    return min((wall - p) / d for p, d, wall in
               [(x, u, 4 if u > 0 else -2), (y, v, 3 if v > 0 else -2.5)]
               if abs(d) > 1e-8)


class DeskewTest(unittest.TestCase):
    def test_paredes_girando(self):
        for mode, delay, phase in (("legacy", .14, .2), ("first_ray", -1, -1)):
            for rate in map(math.radians, [40, -40, 0]):
                with self.subTest(mode=mode, rate=rate):
                    base = Mount(.10, -.04, math.pi/2)
                    inc = math.tau/400 if mode == "legacy" else -math.tau/400
                    start = 0 if mode == "legacy" else -.2
                    ref, times, keep = timing(10, .1, .00025, start, inc, 400, mode, delay, phase)
                    gyro = [(9.7 + .02*i, rate) for i in range(31)]
                    delta = yaw_deltas(gyro, times, ref)
                    ranges = []
                    for j, t in enumerate(times):
                        a = rate*(t-ref)
                        x = math.cos(a)*base.x - math.sin(a)*base.y
                        y = math.sin(a)*base.x + math.cos(a)*base.y
                        ranges.append(pared(x, y, start + inc*j + base.yaw + a))
                    if mode == "legacy":
                        raw_err = (sum((r - pared(base.x, base.y, inc*j + base.yaw))**2
                                       for j, r in enumerate(ranges))/400)**.5
                    fixed, strengths = reproject(
                        ranges, [30.0]*400, start, inc, .1, 10, delta, keep, base)
                    match = [r - pared(base.x, base.y, math.tau*j/400 + base.yaw)
                             for j, r in enumerate(fixed) if math.isfinite(r)]
                    rms = (sum(e*e for e in match)/len(match))**.5
                    self.assertGreater(len(match), 380)
                    self.assertLess(rms, .016 if rate else .01)
                    if mode == "legacy" and rate:
                        self.assertLess(rms, raw_err/2)
                    self.assertEqual(len(strengths), 400)

    def test_integral_velocidad_variable(self):
        gyros = [(i*.02, 2*i*.02) for i in range(51)]
        for t, delta in zip((.1, .5, .99), yaw_deltas(gyros, [.1, .5, .99], .25)):
            self.assertAlmostEqual(delta, t*t - .25**2)

    def test_huecos_y_soporte(self):
        with self.assertRaisesRegex(ValueError, "hueco"):
            yaw_deltas([(0, 0), (.02, 0), (.12, 0)], [.02, .10], .06)
        with self.assertRaises(NeedImu):
            yaw_deltas([(0, 0), (.02, 0)], [.01, .06], .02)
        with self.assertRaisesRegex(ValueError, "principio"):
            yaw_deltas([(.02, 0), (.04, 0)], [.01], .02)

    def test_previene_doble_correccion_y_convencion_incorrecta(self):
        for dt, inc, mode in ((0, math.tau/400, "legacy"),
                              (.00025, math.tau/400, "first_ray"),
                              (.00025, -math.tau/400, "legacy")):
            with self.assertRaises(ValueError):
                timing(10, .1, dt, 0, inc, 400, mode, .14, 0)

    def test_bins_invalidos_sin_interp_y_colisiones(self):
        ranges, intensities = reproject([2.0, 1.0, 0.0, math.nan], [1, 2, 3, 4], 0,
                                         math.pi/2, .1, 10, [0, -math.pi/2, 0, 0],
                                         [True]*4, Mount(0, 0, 0))
        self.assertEqual(ranges, [1.0, math.inf, math.inf, math.inf])
        self.assertEqual(intensities, [2, 0, 0, 0])
