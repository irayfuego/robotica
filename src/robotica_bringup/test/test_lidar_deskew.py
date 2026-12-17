"""Habitación rectangular, IMU sintética y restricciones de entrada."""
from array import array
from collections import deque
import math
import random
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robotica_bringup.lidar_deskew import Mount, NeedImu, reproject, timing, yaw_deltas
import numpy as np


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

def scalar_reproject(ranges, strengths, start, inc, min_range, max_range, delta, keep, mount):
    step = math.tau/len(ranges)
    out = [math.inf] * len(ranges)
    intensity = [0.0] * len(ranges) if len(strengths) == len(ranges) else []
    cm, sm = math.cos(mount.yaw), math.sin(mount.yaw)
    for i, value in enumerate(ranges):
        if not keep[i] or not min_range <= value <= max_range:
            continue
        angle = start + i*inc + mount.yaw
        x, y = mount.x + value*math.cos(angle), mount.y + value*math.sin(angle)
        c, s = math.cos(delta[i]), math.sin(delta[i])
        x, y = c*x - s*y - mount.x, s*x + c*y - mount.y
        r = math.hypot(x, y)
        if not min_range <= r <= max_range:
            continue
        j = math.floor(math.atan2(-sm*x+cm*y, cm*x+sm*y)/step + .5) % len(ranges)
        if r < out[j]:
            out[j] = r
            if intensity:
                intensity[j] = strengths[i]
    return out, intensity


class VectorEquivalenceTest(unittest.TestCase):
    def compare_projection(self, *args):
        ranges, intensities = reproject(*args)
        expected_ranges, expected_intensities = scalar_reproject(*args)
        self.assertEqual(intensities, expected_intensities)
        self.assertEqual([math.isinf(v) for v in ranges], [math.isinf(v) for v in expected_ranges])
        for a, b in zip(ranges, expected_ranges):
            if math.isfinite(a):
                self.assertLess(abs(a-b), .001)

    def test_scans_realisticos_unix_array_float(self):
        rng = random.Random(618)
        epoch = 1_798_000_000.0
        for mode, delay, phase, inc in (("legacy", .14, .2, math.tau/400),
                                         ("first_ray", -1, -1, -math.tau/400)):
            for scan in range(24):
                t = epoch + .111*scan
                start = 0.0 if mode == "legacy" else rng.uniform(-math.tau, 0)
                ref, times, keep = timing(t, .1, .00025, start, inc, 400, mode, delay, phase)
                rates = deque((epoch - .5 + i*.020, -.4 + 0.13*((epoch - .5 + i*.02)-epoch))
                              for i in range(190))
                delta = yaw_deltas(rates, times, ref)
                dt = np.asarray(times)-ref
                analytic = (-.4 + .13*(ref-epoch))*dt + .065*dt**2
                np.testing.assert_allclose(delta, analytic, atol=1e-12, rtol=0)
                if mode == "first_ray":
                    np.testing.assert_array_equal(times, [t+j*.00025 for j in range(400)])
                ranges = array("f", [rng.uniform(.1, 10.1) if i % 23 else float("nan")
                                     for i in range(400)])
                strength = array("f", range(400)) if scan % 2 else array("f")
                self.compare_projection(ranges, strength, start, inc, .1, 10.0, delta, keep,
                                        Mount(.13, -.15, 1.5708))

    def test_empates_limites_rango_y_medio_bin(self):
        step = math.tau/400
        for second in (1, math.nextafter(1.0, math.inf), math.nextafter(1.0, 0)):
            ranges = [1.0, second, .1, 10.0] + [math.inf]*396
            for half in (step/2, math.nextafter(step/2, math.inf), -step/2):
                delta = [0, -step, half, half] + [0.0]*396
                self.compare_projection(ranges, array("f", range(400)), 0, step, .1, 10.0,
                                        delta, [True]*400, Mount(0, 0, 0))
