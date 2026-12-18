"""Apertura de la placa tolerante al orden de encendido (sin ROS ni puerto real)."""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from rrc_lite_ros2.conexion_placa import abrir_placa  # noqa: E402


class Log:
    def __init__(self):
        self.avisos = []

    def warning(self, texto):
        self.avisos.append(texto)


class Fabrica:
    """Falla mientras el dispositivo no existe y luego `fallos_tras_aparecer` veces."""

    def __init__(self, aparece_tras=0, fallos_tras_aparecer=0):
        self.aparece_tras = aparece_tras
        self.fallos = fallos_tras_aparecer
        self.llamadas = 0
        self.sueno = 0

    def existe(self, _device):
        return self.sueno >= self.aparece_tras

    def dormir(self, s):
        self.sueno += s

    def __call__(self, device, baudrate):
        self.llamadas += 1
        if not self.existe(device):
            raise OSError(2, 'No such file or directory')
        if self.fallos > 0:
            self.fallos -= 1
            raise OSError(13, 'Permission denied')
        return ('placa', device, baudrate)


def abrir(f, log, **kw):
    return abrir_placa('/dev/ttyACM0', 1_000_000, log, f, existe=f.existe, dormir=f.dormir, **kw)


class AbrirPlacaTest(unittest.TestCase):
    def test_placa_ya_encendida(self):
        f, log = Fabrica(), Log()
        self.assertEqual(abrir(f, log), ('placa', '/dev/ttyACM0', 1_000_000))
        self.assertEqual((f.llamadas, f.sueno, log.avisos), (1, 0, []))

    def test_espera_a_que_se_encienda(self):
        f, log = Fabrica(aparece_tras=95), Log()
        self.assertEqual(abrir(f, log)[0], 'placa')
        self.assertEqual(f.sueno, 95)
        # un aviso al empezar y un recordatorio cada 30 s, no uno por segundo
        self.assertEqual(len(log.avisos), 4)
        self.assertIn('espero', log.avisos[0])

    def test_permisos_de_udev_tras_aparecer(self):
        f, log = Fabrica(aparece_tras=3, fallos_tras_aparecer=2), Log()
        self.assertEqual(abrir(f, log)[0], 'placa')
        self.assertEqual(sum('reintento' in a for a in log.avisos), 2)

    def test_se_rinde_si_existe_pero_no_abre(self):
        f, log = Fabrica(fallos_tras_aparecer=100), Log()
        with self.assertRaises(OSError):
            abrir(f, log, reintentos=3)
        self.assertEqual(f.llamadas, 4)


if __name__ == '__main__':
    unittest.main()
