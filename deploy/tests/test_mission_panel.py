import json
import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import mission_panel as p


class PanelTest(unittest.TestCase):
    def test_gate_and_owned_process(self):
        env = {"ROBOT_MISION_SIM": "1", "ROS_DOMAIN_ID": "77",
               "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"}
        with patch.dict(os.environ, env), patch.object(p, "_proceso", None), patch.object(p, "_ruta", None):
            self.assertTrue(p.habilitado())
            self.assertFalse(p.cancelar())
            with tempfile.TemporaryDirectory() as d:
                root = Path(d)
                mundo = root / "mundo.yaml"
                mundo.touch()
                proc = Mock()
                proc.poll.return_value = None
                with patch.object(p, "BASE", root), patch.object(p, "MUNDO", mundo), patch.object(p.subprocess, "Popen", return_value=proc) as popen:
                    self.assertTrue(p.iniciar())
                    self.assertFalse(p.iniciar())
                    self.assertIn("--sim", popen.call_args.args[0])
                    for estado in ("guardando", "comparando", "cancelada"):
                        p._ruta.write_text(json.dumps({"estado": estado, "progreso": {}}))
                        self.assertFalse(p.cancelar())
                    p._ruta.write_text(json.dumps({"estado": "explorando", "progreso": {}}))
                    self.assertTrue(p.cancelar())
                    proc.send_signal.assert_called_once_with(p.signal.SIGINT)
                    with patch.dict(os.environ, {"ROS_DOMAIN_ID": "0"}):
                        self.assertFalse(p.cancelar())
                        self.assertFalse(p.iniciar())

    def test_png(self):
        self.assertTrue(p.png(2, 1, [-1, 100]).startswith(bytes.fromhex("89504e47")))
        with self.assertRaises(ValueError):
            p.png(2, 2, [0])
