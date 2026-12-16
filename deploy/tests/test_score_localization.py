"""Prueba offline con mapa PGM sintético, sin ROS ni mapa doméstico."""
import contextlib
import io
import math
from pathlib import Path
import runpy
import sys
import tempfile
from types import SimpleNamespace
import unittest

SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
sys.path.insert(0, str(SCRIPTS))
m = runpy.run_path(str(SCRIPTS / "score_localization.py"))


class TestLocalization(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.addCleanup(self.dir.cleanup)
        folder = Path(self.dir.name)
        yaml = folder/"map.yaml"
        yaml.write_text(
            "image: map.pgm\nmode: trinary\nresolution: 0.1\norigin: [2, -3, 1.5707963267948966]\n"
            "negate: 0\nfree_thresh: 0.196\noccupied_thresh: 0.65\n", encoding="utf-8")
        rows = [bytes(0 if col in (0, 79) or row in (0, 59) else 254
                      for col in range(80)) for row in range(60)]
        # Marcador asimétrico para comprobar el volteo de Y y origen rotado.
        rows[-2] = bytes([0, 205, *rows[-2][2:]])
        (folder/"map.pgm").write_bytes(b"P5\n# ficticio\n80 60\n255\n"+b"".join(rows))
        self.grid = m["load_grid"](yaml)
        self.laser = (-.3, .15, math.pi)
        self.scan = SimpleNamespace(
            angle_min=0.0, angle_increment=math.tau/400, range_min=.1, range_max=10.0,
            ranges=[self.range_in_room(j*math.tau/400 + self.laser[2]) for j in range(400)])

    def range_in_room(self, heading):
        # Láser en coordenadas de la habitación (3.15, 2.3); el mapa gira +90°.
        u, v = math.cos(heading-math.pi/2), math.sin(heading-math.pi/2)
        return min((wall-p)/d for p, d, wall in
                   [(3.15, u, 7.9 if u > 0 else .1), (2.3, v, 5.9 if v > 0 else .1)]
                   if abs(d) > 1e-10)

    def test_map_geometry_and_flip(self):
        self.assertEqual(self.grid.cells[81], -1)
        self.assertEqual(self.grid.cells[58*80+1], 0)
        self.assertTrue(self.grid.matches(self.grid))
        self.assertFalse(self.grid.matches(m["Grid"](80,60,.1,(2,-3,0),self.grid.cells)))
        self.assertEqual(m["pgm"](b"P5\r\n2 1\r\n255\r\n\x00\xfe")[2], b"\x00\xfe")

    def test_aligned_and_offset_pose(self):
        score = m["score"]
        correct = score(self.grid, self.scan, self.laser, 4)
        shifted = score(self.grid, self.scan, (self.laser[0]+.5, *self.laser[1:]), 4)
        self.assertEqual(len(correct[1]), 4)
        self.assertLess(max(correct[2]), .001)
        self.assertGreater(sorted(shifted[2])[len(shifted[2])//2], .3)
        with contextlib.redirect_stdout(io.StringIO()):
            accepted = [(i*200_000_000, self.laser, *correct) for i in range(10)]
            self.assertEqual(m["summarize"](accepted, 0, True), 0)
            self.assertEqual(m["summarize"](accepted, 0, False), 2)
            self.assertEqual(m["summarize"](accepted[:5], 0, True), 2)
            self.assertEqual(m["summarize"](accepted, 8, True), 2)
            moved = (*accepted[-1],)
            accepted[-1] = (moved[0], (self.laser[0]+.1, *self.laser[1:]), *moved[2:])
            self.assertEqual(m["summarize"](accepted, 0, True), 2)
            self.assertEqual(m["summarize"](
                [(i*200_000_000, self.laser, *shifted) for i in range(10)], 0, True), 1)

    def test_unknown_prevents_scoring(self):
        self.assertEqual(self.grid.trace(1.85, -2.85, 0, 9), ("desconocido", None))
        self.assertEqual(self.grid.trace(2.5, -2.9, 0, 9), ("fuera", None))
        self.scan.ranges = [math.inf]*400
        counts, sectors, errors = m["score"](self.grid, self.scan, self.laser, 4)
        self.assertEqual(counts["inválidos"], 100)
        self.assertFalse(sectors or errors)
