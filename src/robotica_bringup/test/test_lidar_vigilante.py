"""Pruebas de la lógica pura de lidar_vigilante y del lidar_reposo tras un respawn (sin ROS)."""
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robotica_bringup.lidar_reposo_logica import (
    ARRANCANDO, EN_REPOSO, GIRANDO, PARANDO, LidarReposo)
from robotica_bringup.lidar_vigilante_logica import (
    LidarVigilante, SIGKILL, SIGTERM, es_driver, fd_serie_muerto)

PUERTO = '/dev/sc_mini'


class ProcFalso:
    """/proc simulado: procesos {pid: (argv0, es_mio, [enlaces fd])}."""

    def __init__(self):
        self.procs = {}
        self.rutas = {PUERTO, '/dev/ttyUSB1'}
        self.senales = []     # (pid, señal)
        self.ignora_term = set()

    def añadir(self, pid, argv0='/opt/ros/lib/m1ct_d2/m1ct_d2', es_mio=True,
               fds=('/dev/ttyUSB1', 'socket:[123]')):
        self.procs[pid] = (argv0, es_mio, list(fds))

    def listar(self):
        return [(pid, a, m) for pid, (a, m, _) in self.procs.items()]

    def enlaces(self, pid):
        if pid not in self.procs:
            raise FileNotFoundError(pid)
        return self.procs[pid][2]

    def existe(self, ruta):
        return ruta in self.rutas

    def senal(self, pid, sig):
        self.senales.append((pid, sig))
        if sig == SIGKILL or (sig == SIGTERM and pid not in self.ignora_term):
            self.procs.pop(pid, None)

    def vivo(self, pid):
        return pid in self.procs


def nuevo(proc, **kw):
    return LidarVigilante(0.0, proc.listar, proc.enlaces, proc.existe, proc.senal, proc.vivo,
                          port=PUERTO, **kw)


class FdMuertoTest(unittest.TestCase):
    def test_deleted(self):
        self.assertTrue(fd_serie_muerto('/dev/ttyUSB0 (deleted)', lambda r: True))
        self.assertTrue(fd_serie_muerto('/dev/ttyACM2 (deleted)', lambda r: True))

    def test_ruta_inexistente(self):
        self.assertTrue(fd_serie_muerto('/dev/ttyUSB0', lambda r: False))
        self.assertFalse(fd_serie_muerto('/dev/ttyUSB0', lambda r: True))

    def test_otros_enlaces_no_cuentan(self):
        self.assertFalse(fd_serie_muerto('/tmp/fichero (deleted)', lambda r: False))
        self.assertFalse(fd_serie_muerto('socket:[1]', lambda r: False))
        self.assertFalse(fd_serie_muerto('/dev/null', lambda r: False))

    def test_nombre_driver(self):
        self.assertTrue(es_driver('/opt/x/m1ct_d2'))
        self.assertTrue(es_driver('m1ct_d2'))
        self.assertFalse(es_driver('/opt/x/m1ct_d2_viewer'))
        self.assertFalse(es_driver('/usr/bin/python3'))
        self.assertFalse(es_driver(''))


class VigilanteTest(unittest.TestCase):
    def test_proceso_sano_no_hace_nada(self):
        p = ProcFalso(); p.añadir(10)
        v = nuevo(p)
        for t in range(0, 60, 2):
            self.assertEqual(v.tick(float(t)), 0)
        self.assertEqual(p.senales, [])
        self.assertEqual(v.reinicios, 0)
        self.assertEqual(v.pop_logs(), [])

    def test_fd_deleted_envia_sigterm(self):
        p = ProcFalso(); p.añadir(10, fds=['/dev/ttyUSB1 (deleted)'])
        v = nuevo(p)
        self.assertEqual(v.tick(2.0), 1)
        self.assertEqual(p.senales, [(10, SIGTERM)])
        self.assertEqual(v.reinicios, 1)
        logs = v.pop_logs()
        self.assertEqual(logs[0][0], 'error')
        self.assertIn('se desconectó del USB', logs[0][1])

    def test_ruta_que_ya_no_existe(self):
        p = ProcFalso(); p.añadir(10, fds=['/dev/ttyUSB7'])
        v = nuevo(p)
        v.tick(2.0)
        self.assertEqual(p.senales, [(10, SIGTERM)])

    def test_sigkill_si_no_muere(self):
        p = ProcFalso(); p.añadir(10, fds=['/dev/ttyUSB1 (deleted)']); p.ignora_term.add(10)
        v = nuevo(p, term_timeout_s=5.0)
        v.tick(2.0)
        v.tick(4.0); v.tick(6.9)
        self.assertEqual(p.senales, [(10, SIGTERM)])
        v.tick(7.0)
        self.assertEqual(p.senales, [(10, SIGTERM), (10, SIGKILL)])
        v.tick(9.0)   # ya no queda pendiente
        self.assertEqual(len(p.senales), 2)
        self.assertEqual(v.reinicios, 1)

    def test_no_sigkill_si_muere_con_sigterm(self):
        p = ProcFalso(); p.añadir(10, fds=['/dev/ttyUSB1 (deleted)'])
        v = nuevo(p)
        v.tick(2.0); v.tick(4.0); v.tick(30.0)
        self.assertEqual(p.senales, [(10, SIGTERM)])

    def test_enfriamiento(self):
        p = ProcFalso(); p.añadir(10, fds=['/dev/ttyUSB1 (deleted)'])
        v = nuevo(p, cooldown_s=15.0)
        v.tick(2.0)
        # el driver relanzado ya nace con el descriptor muerto: hasta pasar 15 s no se toca
        p.añadir(11, fds=['/dev/ttyUSB1 (deleted)'])
        self.assertEqual(v.tick(10.0), 0)
        self.assertEqual(v.tick(16.9), 0)
        self.assertEqual([s for s in p.senales if s[0] == 11], [])
        self.assertEqual(v.tick(17.0), 1)
        self.assertEqual(p.senales[-1], (11, SIGTERM))
        self.assertEqual(v.reinicios, 2)

    def test_puerto_ausente_no_mata_y_avisa_limitado(self):
        p = ProcFalso(); p.añadir(10, fds=['/dev/ttyUSB1 (deleted)'])
        p.rutas.discard(PUERTO)
        v = nuevo(p)
        for t in range(2, 62, 2):          # 60 s -> avisos en t=2 y t=32
            self.assertEqual(v.tick(float(t)), 0)
        self.assertEqual(p.senales, [])
        self.assertEqual(v.reinicios, 0)
        avisos = v.pop_logs()
        self.assertEqual(len(avisos), 2)
        self.assertTrue(all(n == 'warn' for n, _ in avisos))
        # al volver a enchufarlo, se reinicia
        p.rutas.add(PUERTO)
        self.assertEqual(v.tick(62.0), 1)
        self.assertEqual(p.senales, [(10, SIGTERM)])

    def test_varios_procesos(self):
        p = ProcFalso()
        p.añadir(10, fds=['/dev/ttyUSB1 (deleted)'])
        p.añadir(11, fds=['/dev/ttyUSB1 (deleted)'])
        p.añadir(12)                       # sano
        v = nuevo(p)
        self.assertEqual(v.tick(2.0), 2)
        self.assertEqual(sorted(p.senales), [(10, SIGTERM), (11, SIGTERM)])
        self.assertEqual(v.reinicios, 2)
        self.assertIn(12, p.procs)

    def test_otros_nombres_y_otros_usuarios_ignorados(self):
        p = ProcFalso()
        muerto = ['/dev/ttyUSB1 (deleted)']
        p.añadir(10, argv0='/usr/bin/python3', fds=muerto)
        p.añadir(11, argv0='/opt/m1ct_d2_otro', fds=muerto)
        p.añadir(12, es_mio=False, fds=muerto)
        v = nuevo(p)
        self.assertEqual(v.tick(2.0), 0)
        self.assertEqual(p.senales, [])

    def test_enabled_false(self):
        p = ProcFalso(); p.añadir(10, fds=['/dev/ttyUSB1 (deleted)'])
        v = nuevo(p, enabled=False)
        self.assertEqual(v.tick(2.0), 0)
        self.assertEqual(p.senales, [])
        self.assertEqual(v.pop_logs(), [])

    def test_proceso_que_desaparece_al_leer_fd(self):
        p = ProcFalso(); p.añadir(10)
        v = nuevo(p)
        v._listar = lambda: [(10, '/x/m1ct_d2', True), (99, '/x/m1ct_d2', True)]  # 99 ya no existe
        self.assertEqual(v.tick(2.0), 0)


class ReposoTrasRespawnTest(unittest.TestCase):
    """Tras un respawn el driver vuelve a girar y publicar por su cuenta."""

    def nueva(self):
        return LidarReposo(0.0, idle_timeout_s=300.0, sleep_check_s=3.0, wake_check_s=5.0)

    def test_desde_arrancando_un_barrido_lleva_a_girando(self):
        l = self.nueva()
        l.actividad(1000.0, 'x')
        l.estado = ARRANCANDO
        l.barrido(1001.0)
        self.assertEqual(l.estado, GIRANDO)
        self.assertEqual(l.tick(1002.0), ([], GIRANDO))

    def test_desde_en_reposo_un_barrido_lleva_a_girando(self):
        l = self.nueva()
        self.assertEqual(l.tick(300.0), ([2], PARANDO))
        self.assertEqual(l.tick(303.0), ([], EN_REPOSO))
        l.barrido(310.0)   # el driver relanzado gira solo
        self.assertEqual(l.estado, GIRANDO)
        self.assertTrue(l.pop_avisos())
        # y el plazo de reposo vuelve a contar desde el barrido
        self.assertEqual(l.tick(311.0), ([], GIRANDO))
        self.assertEqual(l.tick(310.0 + 300.0), ([2], PARANDO))

    def test_desde_girando_no_hace_nada_raro(self):
        l = self.nueva()
        for t in range(1, 100):
            l.barrido(float(t))
            self.assertEqual(l.tick(float(t)), ([], GIRANDO))
        self.assertEqual(l.pop_avisos(), [])
        self.assertEqual(l.estado, GIRANDO)

    def test_desde_parando_el_respawn_no_deja_atascado(self):
        # Respawn mientras se estaba parando: llegan barridos -> se reenvía la parada
        l = self.nueva()
        self.assertEqual(l.tick(300.0), ([2], PARANDO))
        l.barrido(302.0)
        self.assertEqual(l.tick(303.0), ([2], PARANDO))


if __name__ == '__main__':
    unittest.main()
