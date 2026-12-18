import struct
import sys
import threading
import types
import unittest

try:
    import serial
except ImportError:
    sys.modules["serial"] = types.ModuleType("serial")

from rrc_lite_ros2.hiwonder_board import HiwonderBoard, _crc8
from rrc_lite_ros2.avisador import Avisador


class PuertoFalso:
    out_waiting = 0

    def __init__(self):
        self.tramas = []
        self.fallo = False

    def write(self, data):
        if self.fallo:
            return 0
        self.tramas.append(data)
        return len(data)


class Avisos(unittest.TestCase):
    def setUp(self):
        self.puerto = PuertoFalso()
        board = HiwonderBoard.__new__(HiwonderBoard)
        board._port = self.puerto
        board._lock_port = threading.Lock()
        board._write_timeout = .05
        self.t = 10
        self.avisador = Avisador(board, lambda: self.t)

    def test_trama_y_limite(self):
        self.assertTrue(self.avisador.avisar()[0])
        trama = self.puerto.tramas[0]
        self.assertEqual(trama[:4], bytes([0xaa, 0x55, 2, 8]))
        self.assertEqual(struct.unpack("<HHHH", trama[4:-1]), (1800, 100, 100, 2))
        self.assertEqual(trama[-1], _crc8(trama[2:-1]))
        self.assertFalse(self.avisador.avisar()[0])
        self.assertEqual(len(self.puerto.tramas), 1)
        self.t += 2
        self.assertTrue(self.avisador.avisar()[0])

    def test_escritura_fallida(self):
        self.puerto.fallo = True
        self.assertFalse(self.avisador.avisar()[0])
        self.assertFalse(self.avisador.avisar()[0])
        self.assertEqual(self.puerto.tramas, [])


if __name__ == "__main__":
    unittest.main()
