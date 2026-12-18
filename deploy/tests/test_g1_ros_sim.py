import sys
from pathlib import Path as _P
sys.path.insert(0, str(_P(__file__).resolve().parent.parent / "scripts"))
import math
import unittest
from types import SimpleNamespace as N
from g1_ros_sim import RosSim


class Goal:
    def __init__(self):
        self.pose = N(header=N(), pose=N(position=N(), orientation=N()))


class String:
    pass


class Pruebas(unittest.TestCase):
    def setUp(self):
        self.entorno = {"ROS_DOMAIN_ID": "77", "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"}
        self.eventos = []

    def crear(self, simulacion=True, voz=True):
        return RosSim(Goal, String, lambda g: self.eventos.append(g) or True,
                      self.eventos.append, lambda: voz, lambda: "sello",
                      simulacion=simulacion, entorno=self.entorno)

    def test_goal(self):
        self.assertTrue(self.crear().navegar([1, 2, math.pi]))
        g = self.eventos[0]
        self.assertEqual(g.pose.header.frame_id, "map")
        self.assertEqual(g.pose.header.stamp, "sello")
        self.assertEqual(g.pose.pose.position.x, 1)
        self.assertAlmostEqual(g.pose.pose.orientation.z, 1)
        self.assertAlmostEqual(g.pose.pose.orientation.w, 0)

    def test_voz_publicada_sin_confirmacion(self):
        self.assertFalse(self.crear(voz=False).hablar("hola"))
        self.assertEqual(self.eventos[0].data, "hola")

    def test_entorno_y_optin(self):
        with self.assertRaises(PermissionError):
            self.crear(False)
        r = self.crear()
        self.entorno["ROS_DOMAIN_ID"] = "0"
        with self.assertRaises(PermissionError):
            r.navegar([0, 0, 0])
        self.assertEqual(self.eventos, [])

    def test_pose_invalida(self):
        with self.assertRaises(ValueError):
            self.crear().navegar([0, float("nan"), 0])
