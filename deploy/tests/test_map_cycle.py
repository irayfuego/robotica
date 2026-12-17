"""Ciclo offline, tras aplicar los parches de reanudación y localización.

python3 -B -m unittest discover -s deploy/tests -p test_map_cycle.py -v
"""

import json
import math
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from test_map_versions import FakeRunner, mv
from test_resume_map import ResumeRunner
import robot_panel
from score_localization import load_grid, score


PGM_ROOM = b"P5\n8 8\n255\n" + bytes(
    0 if row in (0, 7) or col in (0, 7) else 254
    for row in range(8) for col in range(8)
)
YAML_ROOM = ("image: %s.pgm\nmode: trinary\nresolution: 0.1\n"
             "origin: [-1.0, -2.0, 0.0]\nnegate: 0\nfree_thresh: 0.25\noccupied_thresh: 0.65\n")


class MapCycleTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.maps = self.root / "maps"
        self.active_map = self.root / "robot_map"
        self.saver = FakeRunner(pgm=PGM_ROOM, yaml=YAML_ROOM)
        result, msg = mv.save_version(self.maps, "cuarto", "ficticio", self.saver,
                                      clock=lambda: 1797400000.0, mode="mapping")
        self.assertEqual(result, mv.OK, msg)
        self.version, = mv.list_maps(self.maps, None)
        self.name = self.version["name"]
        self.assertTrue(self.version["reanudable"])
        self.yaml_path = Path(mv.yaml_path(self.maps, self.name))
        self.assertEqual(mv.activate(self.maps, self.name, self.active_map)[0], mv.OK)

    def snapshot(self):
        return {path.relative_to(self.root): path.read_bytes()
                for path in self.root.rglob("*") if path.is_file()}

    def resume(self, runner):
        args = {"name": self.name, "inicio": "primer_nodo", "confirmacion": self.name}
        with patch.object(robot_panel, "MAPS_DIR", self.maps), \
             patch.object(robot_panel, "get_mode", return_value="mapping"), \
             patch.object(robot_panel, "despertar_lidar", return_value=True), \
             patch.object(mv, "make_ros_runner", return_value=runner):
            return robot_panel.do_action("resume_map", json.dumps(args))

    def test_promoted_prefix_reopens_same_graph_and_scores_saved_room(self):
        before = self.snapshot()
        runner = ResumeRunner()
        self.assertEqual(self.resume(runner)[0], mv.PENDIENTE)
        command, _ = runner.calls[-1]
        prefix = Path(json.loads(command[-1])["filename"])
        self.assertEqual(prefix, self.yaml_path.with_suffix(""))
        save_cmd = next(call for call in self.saver.calls if "map_saver_cli" in call)
        serialize_cmd = next(call for call in self.saver.calls if mv.SERIALIZE_SERVICE in call
                             and call[:3] == ["ros2", "service", "call"])
        staged_prefix = Path(save_cmd[save_cmd.index("-f") + 1])
        self.assertEqual(staged_prefix, Path(serialize_cmd[-1].split("'", 2)[1]))
        self.assertEqual(prefix.name, staged_prefix.name)
        self.assertEqual(staged_prefix.parent.parent, prefix.parent.parent)
        self.assertFalse(staged_prefix.parent.exists())
        for suffix in (".posegraph", ".data"):
            self.assertEqual(prefix.with_suffix(suffix).read_bytes(), b"grafo")

        active_yaml = Path(self.active_map.read_text(encoding="utf-8").strip())
        self.assertEqual(active_yaml, prefix.with_suffix(".yaml"))
        grid = load_grid(active_yaml)
        self.assertEqual((grid.width, grid.height, grid.resolution, grid.origin),
                         (8, 8, 0.1, (-1.0, -2.0, 0.0)))
        # Cuatro rayos cardinales desde el centro, a 0,30 m de cada muro.
        scan = SimpleNamespace(angle_min=0.0, angle_increment=math.pi / 2,
                               range_min=0.05, range_max=2.0, ranges=[0.3] * 4)
        counts, sectors, errors = score(grid, scan, (-0.6, -1.6, 0.0), 1)
        self.assertEqual((counts["pared"], len(sectors), len(errors)), (4, 4, 4))
        self.assertLess(max(errors), 1e-9)
        self.assertEqual(self.snapshot(), before)

    def test_timeout_and_failed_save_preserve_previous_version(self):
        before = self.snapshot()
        entries = sorted(self.maps.iterdir())
        runner = ResumeRunner(call=(mv.TIMEOUT, "timeout simulado"))
        code, msg = self.resume(runner)
        self.assertEqual(code, mv.ERROR)
        self.assertIn("indeterminada", msg)
        self.assertEqual(sum(mv.DESERIALIZE_SERVICE in argv and "call" in argv
                             for argv, _ in runner.calls), 1)
        self.assertEqual(self.snapshot(), before)
        code, _ = mv.save_version(self.maps, "cuarto", "fallo ficticio", FakeRunner(saver_rc=7),
                                  clock=lambda: 1797400000.0, mode="mapping")
        self.assertEqual(code, mv.ERROR)
        self.assertEqual(sorted(self.maps.iterdir()), entries)
        self.assertEqual(self.snapshot(), before)
        self.assertTrue(mv.list_maps(self.maps, str(self.yaml_path))[0]["activo"])


if __name__ == "__main__":
    unittest.main()
