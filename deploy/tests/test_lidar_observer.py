import math
import unittest

import sys
from pathlib import Path as _P
sys.path.insert(0, str(_P(__file__).resolve().parent.parent / "scripts"))
from lidar_observer import Observer, clusters


def scan(indices):
    a = [float("inf")] * 360
    for i, r in indices:
        for j in range(-2, 3):
            a[(i+j) % 360] = r
    return a


def update(o, ranges, stamp=10, now=10):
    return o.update(ranges, 0, math.pi/180, .1, 10, stamp, now)


class ObserverTest(unittest.TestCase):
    def test_follow_and_seam(self):
        o = Observer()
        out = update(o, scan([(0, 1)]))
        self.assertEqual(out["status"], "observed")
        self.assertAlmostEqual(out["bearing"], 0, places=5)
        self.assertAlmostEqual(out["distance_error"], .2, places=2)

    def test_watch(self):
        o = Observer("watch")
        self.assertIsNone(update(o, scan([(90, 1.2)]))["approaching"])
        self.assertTrue(update(o, scan([(90, 1)]), 10.1, 10.1)["approaching"])
        self.assertFalse(update(o, scan([(90, 1)]), 10.2, 10.2)["approaching"])

    def test_ambiguous(self):
        self.assertEqual(update(Observer(), scan([(90, 1), (270, 1)]))["reason"], "ambiguous")

    def test_lost(self):
        o = Observer()
        update(o, scan([(0, 1)]))
        self.assertEqual(update(o, scan([(180, 1)]), 10.1, 10.1)["reason"], "lost")

    def test_stale_and_future(self):
        for now in (9, 11, float("nan")):
            self.assertEqual(update(Observer(), scan([(0, 1)]), 10, now)["reason"], "stale")

    def test_repeated_stamp(self):
        o = Observer()
        update(o, scan([(0, 1)]))
        self.assertEqual(update(o, scan([(0, 1)]))["reason"], "clock")

    def test_invalid(self):
        self.assertEqual(Observer().update([], 0, 0, 0, 1, 10, 10)["reason"], "invalid")
        self.assertEqual(update(Observer(), [float("nan")]*360)["reason"], "lost")

    def test_wall_rejected(self):
        self.assertEqual(clusters([1]*360, 0, math.pi/180, .1, 10), [])

    def test_bad_config(self):
        with self.assertRaises(ValueError):
            Observer("unknown")


if __name__ == "__main__":
    unittest.main()
