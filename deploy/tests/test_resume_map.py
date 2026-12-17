"""Pruebas del panel y la llamada de reanudacion con ROS simulado."""

import json
import math
from pathlib import Path
import os
import stat
from types import SimpleNamespace
import tempfile
import unittest
from unittest.mock import patch

from test_map_versions import PGM, YAML_OK, mv
import robot_panel


ACK = "requester: making request: ...\n\nresponse:\nslam_toolbox.srv.DeserializePoseGraph_Response()"


class ResumeRunner:
    def __init__(self, state=(0, "active [3]"), service=(0, mv.DESERIALIZE_TYPE), call=(0, ACK)):
        code, kind = service
        listing = "/otro/servicio [std_srvs/srv/Empty]"
        if code == 0 and "/" in kind and " " not in kind:
            listing += "\n%s [%s]" % (mv.DESERIALIZE_SERVICE, kind)
        self.responses = {"lifecycle": state, "list": (code, listing if code == 0 else kind),
                          "call": call}
        self.calls = []

    def __call__(self, argv, timeout):
        self.calls.append((argv, timeout))
        return self.responses[argv[1] if argv[1] == "lifecycle" else argv[2]]


class ResumeTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory(prefix="resume ' ")
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.name = "2026-12-16_19-01-20_pasillo"
        self.folder = self.root / self.name
        self.folder.mkdir()
        (self.folder / (self.name + ".pgm")).write_bytes(PGM)
        (self.folder / (self.name + ".yaml")).write_text(YAML_OK % self.name, encoding="utf-8")
        for ext in ("posegraph", "data"):
            (self.folder / (self.name + "." + ext)).write_bytes(b"grafo ficticio")
        info = {"version": self.name, "estado": "completo", "guardado": {"navegacion": True, "grafo": True}}
        (self.folder / "info.json").write_text(json.dumps(info), encoding="utf-8")
        self.runner = ResumeRunner()

    def resume(self, **overrides):
        fields = dict(maps_dir=self.root, ident=self.name, start="primer_nodo", pose=None,
                      confirmation=self.name, runner=self.runner, mode="mapping")
        return mv.resume_version(**(fields | overrides))

    def test_first_node_uses_a_single_json_argument_and_only_reports_ack(self):
        saved = {p.name: p.read_bytes() for p in self.folder.iterdir()}
        code, message = self.resume()
        self.assertEqual(code, mv.PENDIENTE)
        self.assertIn("sin confirmar", message)
        (args, timeout) = self.runner.calls[-1]
        self.assertEqual(args[:-1], ["ros2", "service", "call", mv.DESERIALIZE_SERVICE, mv.DESERIALIZE_TYPE])
        payload = json.loads(args[-1])
        self.assertEqual(payload, {"filename": str(self.folder / self.name), "match_type": 1,
                                   "initial_pose": {"x": 0, "y": 0, "theta": 0}})
        self.assertEqual(timeout, mv.DESERIALIZE_TIMEOUT)
        self.assertEqual(len(self.runner.calls), 3)
        for argv, _ in self.runner.calls[:2]:      # consultas sin el daemon de ros2
            self.assertEqual(argv[-3:], ["--no-daemon", "--spin-time", str(mv.DISCOVERY_SPIN_S)])
        self.assertEqual(saved, {p.name: p.read_bytes() for p in self.folder.iterdir()})

    def test_given_pose_converts_degrees_and_uses_mapping_type_2(self):
        code, _ = self.resume(start="pose_dada", pose={"x": -1.25, "y": 2.5, "yaw_deg": 450})
        self.assertEqual(code, mv.PENDIENTE)
        payload = json.loads(self.runner.calls[-1][0][-1])
        self.assertEqual(payload["match_type"], 2)
        self.assertEqual(payload["initial_pose"], {"x": -1.25, "y": 2.5, "theta": math.pi / 2})

    def test_missing_confirmation_and_wrong_modes_do_not_call_ros(self):
        for fields in ({"confirmation": None}, {"confirmation": "otra"}, {"mode": "navigation"}, {"mode": "full"}):
            with self.subTest(fields=fields):
                self.assertEqual(self.resume(**fields)[0], mv.ERROR)
        self.assertEqual(self.runner.calls, [])

    def test_bad_poses_and_modes(self):
        poses = [None, [], {}, {"x": True, "y": 0, "yaw_deg": 0},
                 {"x": 0, "y": "1", "yaw_deg": 0}, {"x": 0, "y": 0, "yaw_deg": math.nan},
                 {"x": math.inf, "y": 0, "yaw_deg": 0}, {"x": 10**400, "y": 0, "yaw_deg": 0}]
        for pose in poses:
            self.assertEqual(self.resume(start="pose_dada", pose=pose)[0], mv.ERROR)
        self.assertEqual(self.resume(start="localizar")[0], mv.ERROR)
        self.assertEqual(self.resume(pose={"x": 1})[0], mv.ERROR)
        self.assertEqual(self.runner.calls, [])

    def test_traversal_absolute_old_and_inexact_ids(self):
        (self.root / "viejo.yaml").write_text(YAML_OK % "viejo", encoding="utf-8")
        (self.root / "viejo.pgm").write_bytes(PGM)
        for ident in ("viejo", "../" + self.name, str(self.folder), self.name + "\n", self.name + ".posegraph"):
            self.assertEqual(self.resume(ident=ident, confirmation=ident)[0], mv.ERROR)
        self.assertEqual(self.runner.calls, [])

    def test_partial_missing_empty_or_wrong_files_are_rejected(self):
        info_path = self.folder / "info.json"
        original = info_path.read_text(encoding="utf-8")
        info = json.loads(original)
        info["estado"] = "parcial"
        info_path.write_text(json.dumps(info), encoding="utf-8")
        self.assertFalse(mv.list_maps(self.root, None)[0]["reanudable"])
        self.assertEqual(self.resume()[0], mv.ERROR)
        info_path.write_text(original, encoding="utf-8")
        data = self.folder / (self.name + ".data")
        data.unlink()
        self.assertEqual(self.resume()[0], mv.ERROR)
        data.write_bytes(b"")
        self.assertEqual(self.resume()[0], mv.ERROR)
        data.write_bytes(b"not empty")
        pgm = self.folder / (self.name + ".pgm")
        pgm.write_bytes(PGM[:-1])
        self.assertEqual(self.resume()[0], mv.ERROR)
        self.assertEqual(self.runner.calls, [])

    def test_linked_version_or_graph_is_rejected(self):
        linked_name = self.name + "-enlace"
        folder_link = self.root / linked_name
        graph = self.folder / (self.name + ".posegraph")
        try:
            folder_link.symlink_to(self.folder, target_is_directory=True)
            target = self.root / "otro-grafo"
            graph.replace(target)
            graph.symlink_to(target)
        except OSError:
            # Windows sin privilegio de symlink: simula los resultados del FS.
            if not graph.exists():
                graph.write_bytes(b"grafo ficticio")
            with patch.object(mv.os.path, "islink", return_value=True):
                self.assertEqual(self.resume()[0], mv.ERROR)
            real_lstat = os.lstat

            def lstat(path, *args, **kwargs):
                if Path(path) == graph:
                    return SimpleNamespace(st_mode=stat.S_IFLNK, st_size=1)
                return real_lstat(path, *args, **kwargs)

            with patch.object(mv.os, "lstat", side_effect=lstat):
                self.assertEqual(self.resume()[0], mv.ERROR)
        else:
            self.assertEqual(self.resume(ident=linked_name, confirmation=linked_name)[0], mv.ERROR)
            self.assertEqual(self.resume()[0], mv.ERROR)
        self.assertEqual(self.runner.calls, [])

    def test_inactive_or_wrong_service_does_not_send_deserialization(self):
        for runner, calls in ((ResumeRunner(state=(0, "inactive [2]")), 1),
                              (ResumeRunner(service=(1, "not found")), 2),
                              (ResumeRunner(service=(0, "std_srvs/srv/Empty")), 2)):
            code, msg = self.resume(runner=runner)
            self.assertEqual(code, mv.ERROR)
            self.assertIn("No se solicitó", msg)
            self.assertEqual(len(runner.calls), calls)

    def test_timeout_nonzero_or_missing_ack_is_indeterminate_and_not_retried(self):
        for outcome in ((mv.TIMEOUT, "timeout"), (1, "fallo del cliente"), (0, "sin acuse")):
            runner = ResumeRunner(call=outcome)
            code, message = self.resume(runner=runner)
            self.assertEqual(code, mv.ERROR)
            self.assertIn("indeterminada", message)
            self.assertEqual(len(runner.calls), 3)

    def test_panel_dispatch_and_bad_payload(self):
        with patch.object(robot_panel, "MAPS_DIR", self.root), \
             patch.object(robot_panel, "get_mode", return_value="mapping"), \
             patch.object(robot_panel, "despertar_lidar", return_value=True), \
             patch.object(mv, "make_ros_runner", return_value=self.runner):
            self.assertEqual(robot_panel.do_action("resume_map", "[]")[0], mv.ERROR)
            bad = {"name": self.name, "inicio": "primer_nodo", "confirmacion": False}
            self.assertEqual(robot_panel.do_action("resume_map", json.dumps(bad))[0], mv.ERROR)
            self.assertFalse(self.runner.calls)
            bad["confirmacion"] = self.name
            self.assertEqual(robot_panel.do_action("resume_map", json.dumps(bad))[0], mv.PENDIENTE)
        self.assertIn("Sustituir la sesión de mapeo", robot_panel.PAGE)


if __name__ == "__main__":
    unittest.main()
