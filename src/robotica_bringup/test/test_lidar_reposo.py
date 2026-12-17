"""Pruebas de la lógica pura de lidar_reposo (sin ROS)."""
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robotica_bringup.lidar_reposo_logica import (
    ARRANCANDO, EN_REPOSO, GIRANDO, PARANDO, DetectorJoy, LidarReposo,
    hay_movimiento, meta_activa, validar_enabled, validar_idle_timeout)

T = 300.0


def nueva(**kw):
    return LidarReposo(0.0, idle_timeout_s=T, sleep_check_s=3.0, wake_check_s=5.0, **kw)


def dormida():
    """Lógica ya en reposo (orden 2 en t=T, sin barridos después)."""
    l = nueva()
    assert l.tick(T) == ([2], PARANDO)
    assert l.tick(T + 3) == ([], EN_REPOSO)
    return l


class ReposoTest(unittest.TestCase):
    def test_no_publica_al_arrancar(self):
        l = nueva()
        self.assertEqual(l.estado, GIRANDO)
        self.assertEqual(l.tick(0.0), ([], GIRANDO))

    def test_duerme_exactamente_tras_el_plazo(self):
        l = nueva()
        self.assertEqual(l.tick(T - 0.5), ([], GIRANDO))
        self.assertEqual(l.tick(T), ([2], PARANDO))

    def test_actividad_reinicia_plazo(self):
        l = nueva()
        l.actividad(100.0)
        self.assertEqual(l.tick(T), ([], GIRANDO))
        self.assertEqual(l.tick(100.0 + T), ([2], PARANDO))

    def test_boton_mantenido_impide_dormir(self):
        l, joy = nueva(), DetectorJoy(0.3)
        for i in range(1, 2 * int(T)):   # 1 mensaje/s con RB mantenido
            if joy.procesar([0, 0, 0, 0, 0, 1], [0.0, 0.0]):
                l.actividad(float(i))
            self.assertEqual(l.tick(float(i)), ([], GIRANDO))

    def test_eje_en_reposo_en_uno_no_cuenta(self):
        joy = DetectorJoy(0.3)
        self.assertFalse(joy.procesar([0, 0], [1.0, -1.0, 0.0]))
        self.assertFalse(joy.procesar([0, 0], [1.0, -1.0, 0.0]))
        self.assertFalse(joy.procesar([0, 0], [1.0, -1.0, 0.1]))  # ruido
        l = nueva()
        self.assertEqual(l.tick(T), ([2], PARANDO))

    def test_eje_que_cambia_cuenta(self):
        joy = DetectorJoy(0.3)
        self.assertFalse(joy.procesar([], [1.0, 0.0]))
        self.assertTrue(joy.procesar([], [1.0, 0.5]))
        self.assertFalse(joy.procesar([], [1.0, 0.5]))
        self.assertTrue(joy.procesar([], [-1.0, 0.5]))   # gatillo pulsado a fondo

    def test_hay_movimiento_y_meta_activa(self):
        self.assertFalse(hay_movimiento((0.0, 0.0, 0.0, 0.0, 0.0, 0.0)))
        self.assertTrue(hay_movimiento((0.0, 0.0, 0.0, 0.0, 0.0, 0.2)))
        self.assertFalse(meta_activa([]))
        self.assertFalse(meta_activa([4, 5, 6]))   # SUCCEEDED, CANCELED, ABORTED
        self.assertTrue(meta_activa([4, 2]))
        self.assertTrue(meta_activa([1]))
        self.assertTrue(meta_activa([3]))

    def test_cmd_vel_no_nulo_despierta(self):
        l = dormida()
        l.actividad(T + 10, 'movimiento')
        self.assertEqual(l.tick(T + 10), ([1], ARRANCANDO))

    def test_ocupado_despierta_y_mantiene_despierto(self):
        l = dormida()
        l.ocupado(T + 10, True)
        self.assertEqual(l.tick(T + 10), ([1], ARRANCANDO))
        l.barrido(T + 11.5)
        self.assertEqual(l.estado, GIRANDO)
        self.assertEqual(l.tick(T + 5 * T), ([], GIRANDO))   # sigue ocupado
        l.ocupado(T + 5 * T, False)
        self.assertEqual(l.tick(T + 6 * T - 1), ([], GIRANDO))
        self.assertEqual(l.tick(T + 6 * T), ([2], PARANDO))

    def test_mantener_impide_dormir_y_despierta(self):
        l = nueva()
        l.mantener(True)
        self.assertEqual(l.tick(10 * T), ([], GIRANDO))
        l.mantener(False)
        self.assertEqual(l.tick(10 * T + 1), ([], GIRANDO))
        self.assertEqual(l.tick(11 * T), ([2], PARANDO))
        l2 = dormida()
        l2.mantener(True)
        self.assertEqual(l2.tick(T + 10), ([1], ARRANCANDO))

    def test_parada_reintenta_tres_veces_y_vuelve_a_girar(self):
        l = nueva()
        self.assertEqual(l.tick(T), ([2], PARANDO))
        t = T
        for intento in (2, 3):
            t += 3.0
            l.barrido(t - 0.1)   # sigue girando
            self.assertEqual(l.tick(t), ([2], PARANDO), intento)
        t += 3.0
        l.barrido(t - 0.1)
        self.assertEqual(l.tick(t), ([], GIRANDO))
        self.assertTrue(l.pop_avisos())
        # el temporizador de reposo se reinició
        self.assertEqual(l.tick(t + T - 1), ([], GIRANDO))
        self.assertEqual(l.tick(t + T), ([2], PARANDO))

    def test_parada_efectiva_tras_un_reintento(self):
        l = nueva()
        l.tick(T)
        l.barrido(T + 2.0)
        self.assertEqual(l.tick(T + 3), ([2], PARANDO))
        self.assertEqual(l.tick(T + 6), ([], EN_REPOSO))

    def test_arranque_reintenta_indefinidamente(self):
        l = dormida()
        l.actividad(T + 10)
        self.assertEqual(l.tick(T + 10), ([1], ARRANCANDO))
        t = T + 10
        for _ in range(30):
            self.assertEqual(l.tick(t + 4.9), ([], ARRANCANDO))
            t += 5.0
            self.assertEqual(l.tick(t), ([1], ARRANCANDO))
        self.assertLess(len(l.pop_avisos()), 30)   # el log no se inunda

    def test_actividad_durante_parando_despierta(self):
        l = nueva()
        l.tick(T)
        l.actividad(T + 1, 'mando')
        self.assertEqual(l.tick(T + 1.5), ([1], ARRANCANDO))

    def test_enabled_false_no_duerme_y_despierta(self):
        l = nueva(enabled=False)
        self.assertEqual(l.tick(10 * T), ([], GIRANDO))
        l2 = dormida()
        l2.enabled = False
        self.assertEqual(l2.tick(T + 10), ([1], ARRANCANDO))

    def test_primer_barrido_pasa_a_girando_y_reinicia_plazo(self):
        l = dormida()
        l.actividad(T + 10)
        l.tick(T + 10)
        l.barrido(T + 11.5)
        self.assertEqual(l.estado, GIRANDO)
        self.assertEqual(l.tick(T + 11.5 + T - 1), ([], GIRANDO))
        self.assertEqual(l.tick(T + 11.5 + T), ([2], PARANDO))

    def test_cambios_con_motivo(self):
        l = nueva()
        l.tick(T)
        (estado, motivo), = l.pop_cambios()
        self.assertEqual(estado, PARANDO)
        self.assertIn('300', motivo)


class CambiosEnVivoTest(unittest.TestCase):
    def test_plazo_cero_equivale_a_desactivado(self):
        l = LidarReposo(0.0, idle_timeout_s=0.0)
        self.assertFalse(l.ahorro_activo)
        self.assertEqual(l.tick(100 * T), ([], GIRANDO))

    def test_plazo_cero_despierta_si_dormia(self):
        l = dormida()
        l.set_idle_timeout(T + 10, 0)
        self.assertEqual(l.tick(T + 10), ([1], ARRANCANDO))
        (_, _), (_, motivo) = l.pop_cambios()[-2:]
        self.assertIn('desactivado', motivo)

    def test_set_enabled_false_despierta_y_true_reinicia_plazo(self):
        l = dormida()
        l.set_enabled(T + 10, False)
        self.assertEqual(l.tick(T + 10), ([1], ARRANCANDO))
        l.barrido(T + 11)
        l.set_enabled(T + 50, True)
        self.assertEqual(l.tick(T + 50 + T - 1), ([], GIRANDO))
        self.assertEqual(l.tick(T + 50 + T), ([2], PARANDO))

    def test_cambiar_plazo_en_vivo(self):
        l = nueva()
        l.set_idle_timeout(10.0, 120)
        self.assertEqual(l.idle_timeout_s, 120.0)
        self.assertEqual(l.tick(119.0), ([], GIRANDO))   # cuenta desde la última actividad (0)
        self.assertEqual(l.tick(120.0), ([2], PARANDO))

    def test_reactivar_desde_cero_cuenta_desde_ahora(self):
        l = LidarReposo(0.0, idle_timeout_s=0.0)
        l.set_idle_timeout(1000.0, 120)
        self.assertEqual(l.tick(1119.0), ([], GIRANDO))
        self.assertEqual(l.tick(1120.0), ([2], PARANDO))

    def test_setters_rechazan_valores_invalidos(self):
        l = nueva()
        for malo in (-1, -0.1, float('nan'), float('inf'), True, '300', None):
            with self.assertRaises(ValueError, msg=repr(malo)):
                l.set_idle_timeout(1.0, malo)
        for malo in (1, 0, 'true', None, 1.0):
            with self.assertRaises(ValueError, msg=repr(malo)):
                l.set_enabled(1.0, malo)
        self.assertEqual(l.idle_timeout_s, T)
        self.assertTrue(l.enabled)

    def test_validadores(self):
        self.assertEqual(validar_idle_timeout(0), (True, ''))
        self.assertEqual(validar_idle_timeout(300.0), (True, ''))
        self.assertFalse(validar_idle_timeout(-5)[0])
        self.assertFalse(validar_idle_timeout(False)[0])
        self.assertTrue(validar_enabled(False)[0])
        self.assertFalse(validar_enabled(1)[0])


if __name__ == '__main__':
    unittest.main()
