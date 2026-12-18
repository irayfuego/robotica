"""Pruebas offline de la tracción 2WD (cinemática diferencial y cableado del nodo)."""
import importlib
import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import MagicMock, Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from rrc_lite_ros2 import drive_profile
from rrc_lite_ros2.differential_kinematics import DifferentialKinematics
from rrc_lite_ros2.mecanum_kinematics import MecanumKinematics
from rrc_lite_ros2.motor_guard import MotorGuard, ZERO

R = 0.0325
VIA = 0.130
K = 4.10
CIRC = 2.0 * math.pi * R


def stamp(now):
    return round((100.0 + now) * 1_000_000_000)


def kin():
    return DifferentialKinematics(VIA, R, K)


class DifferentialTests(unittest.TestCase):
    def test_avance_y_retroceso(self):
        rps = dict(kin().cmd_vel_to_motor_rps(0.2, 0.0, 0.0))
        esperado = 0.2 / CIRC * K
        self.assertAlmostEqual(rps[1], esperado)    # derecha, signo +1
        self.assertAlmostEqual(rps[2], -esperado)   # izquierda, signo -1
        rps = dict(kin().cmd_vel_to_motor_rps(-0.2, 0.0, 0.0))
        self.assertAlmostEqual(rps[1], -esperado)
        self.assertAlmostEqual(rps[2], esperado)

    def test_giro_antihorario_y_horario(self):
        # wz > 0: la derecha avanza y la izquierda retrocede
        rps = dict(kin().cmd_vel_to_motor_rps(0.0, 0.0, 1.0))
        v = 1.0 * VIA / 2.0 / CIRC * K
        self.assertAlmostEqual(rps[1], v)
        self.assertAlmostEqual(rps[2], v)    # izq retrocede (v<0) * signo -1 = +v
        rps = dict(kin().cmd_vel_to_motor_rps(0.0, 0.0, -1.0))
        self.assertAlmostEqual(rps[1], -v)
        self.assertAlmostEqual(rps[2], -v)

    def test_canales_libres_orden_y_vy(self):
        salida = kin().cmd_vel_to_motor_rps(0.2, 0.0, 0.7)
        self.assertEqual([i for i, _ in salida], [1, 2, 3, 4])
        rps = dict(salida)
        self.assertEqual(rps[3], 0.0)
        self.assertEqual(rps[4], 0.0)
        self.assertEqual(salida, kin().cmd_vel_to_motor_rps(0.2, 5.0, 0.7))
        self.assertFalse(kin().mecanum)

    def test_coherente_con_el_4wd_validado(self):
        L = (0.148 + 0.140) / 2.0
        dif = DifferentialKinematics(track_width=2 * L, wheel_radius=R, rps_calib=4.10)
        mec = MecanumKinematics(0.148, 0.140, R, rps_calib=4.10,
                                body_reversed=True, mecanum=False)
        for i in range(11):
            vx = -0.25 + 0.05 * i
            for j in range(13):
                wz = -1.5 + 0.25 * j
                a = dict(dif.cmd_vel_to_motor_rps(vx, 0.0, wz))
                b = dict(mec.cmd_vel_to_motor_rps(vx, 0.0, wz))
                self.assertAlmostEqual(a[1], b[1], delta=1e-9)
                self.assertAlmostEqual(a[2], b[2], delta=1e-9)

    def test_ida_y_vuelta(self):
        k = kin()
        for vx, wz in ((0.2, 0.0), (-0.1, 0.8), (0.0, -1.5), (0.25, 1.5)):
            rps = [v for _, v in k.cmd_vel_to_motor_rps(vx, 0.0, wz)]
            salida = k.motor_rps_to_cmd_vel(rps)
            self.assertAlmostEqual(salida[0], vx)
            self.assertEqual(salida[1], 0.0)
            self.assertAlmostEqual(salida[2], wz)

    def test_ida_y_vuelta_canales_personalizados(self):
        k = DifferentialKinematics(VIA, R, K, left_motor=(4, 1), right_motor=(3, -1))
        rps = [v for _, v in k.cmd_vel_to_motor_rps(0.15, 0.0, -0.4)]
        self.assertEqual((rps[0], rps[1]), (0.0, 0.0))
        vx, _, wz = k.motor_rps_to_cmd_vel(rps)
        self.assertAlmostEqual(vx, 0.15)
        self.assertAlmostEqual(wz, -0.4)

    def test_validacion(self):
        malos = [
            dict(left_motor=(1, 1), right_motor=(1, 1)),        # ids repetidos
            dict(left_motor=(0, 1)), dict(left_motor=(5, 1)),   # fuera de rango
            dict(right_motor=(True, 1)),                        # bool como id
            dict(left_motor=(2.0, 1)),                          # id no entero
            dict(left_motor=(2, 0)), dict(left_motor=(2, 2)),   # signo invalido
            dict(right_motor=(1, True)),                        # signo bool
            dict(left_motor=(2,)), dict(left_motor=None),       # forma incorrecta
        ]
        for kw in malos:
            with self.assertRaises(ValueError, msg=str(kw)):
                DifferentialKinematics(VIA, R, K, **kw)
        for via, radio, calib in ((0, R, K), (-1, R, K), (math.inf, R, K), (math.nan, R, K),
                                  (VIA, 0, K), (VIA, -R, K), (VIA, math.inf, K),
                                  (VIA, R, 0), (VIA, R, -4.1), (VIA, R, math.inf),
                                  (True, R, K), ('0.13', R, K)):
            with self.assertRaises(ValueError, msg=str((via, radio, calib))):
                DifferentialKinematics(via, radio, calib)


class DriveProfileTests(unittest.TestCase):
    def test_check_drive(self):
        self.assertEqual(drive_profile.DRIVES, ('4wd', '2wd'))
        self.assertEqual(drive_profile.check_drive('4wd'), '4wd')
        self.assertEqual(drive_profile.check_drive('2wd'), '2wd')
        for malo in ('xyz', '', '2WD', None):
            with self.assertRaises(ValueError):
                drive_profile.check_drive(malo)

    def test_base_link_x(self):
        self.assertEqual(drive_profile.base_link_x('4wd'), 0.0)
        self.assertEqual(drive_profile.base_link_x('2wd'), drive_profile.BASE_LINK_X_2WD)
        self.assertEqual(drive_profile.BASE_LINK_X_2WD, 0.074)
        with self.assertRaises(ValueError):
            drive_profile.base_link_x('3wd')

    def test_check_2wd_frame(self):
        drive_profile.check_2wd_frame(False, False)
        with self.assertRaises(ValueError):
            drive_profile.check_2wd_frame(True, False)
        with self.assertRaises(ValueError):
            drive_profile.check_2wd_frame(False, True)


class GuardDiferencialTests(unittest.TestCase):
    def setUp(self):
        self.board = Mock()
        self.guard = MotorGuard(self.board, kin(), Mock(), 2.0, 1000.0)
        self.guard.update_imu(0.0, 0.0)

    def send(self, value, now, explicit=False):
        self.guard.command(value, stamp(now), stamp(now), now, explicit_zero=explicit)

    def tick(self, now):
        self.guard.update_imu(now, 0.0)
        self.guard.tick(now, stamp(now))

    def desbloquear(self):
        self.send(ZERO, .01, explicit=True)

    def test_avance_cuatro_entradas(self):
        self.desbloquear()
        self.send((0.1, 0.0, 0.0), .02)
        self.tick(.04)
        self.board.set_motor_speed.assert_called()
        orden = dict(self.board.set_motor_speed.call_args.args[0])
        self.assertEqual(len(self.board.set_motor_speed.call_args.args[0]), 4)
        self.assertEqual(orden[3], 0.0)
        self.assertEqual(orden[4], 0.0)
        self.assertGreater(orden[1], 0.0)
        self.assertLess(orden[2], 0.0)

    def test_escala_manteniendo_proporcion(self):
        self.desbloquear()
        # 0.2 m/s y 1.0 rad/s -> ruedas muy por encima de 2 rps
        pedido = dict(kin().cmd_vel_to_motor_rps(0.2, 0.0, 1.0))
        self.assertGreater(max(abs(v) for v in pedido.values()), 2.0)
        self.send((0.2, 0.0, 1.0), .02)
        self.tick(.04)
        orden = dict(self.board.set_motor_speed.call_args.args[0])
        self.assertAlmostEqual(max(abs(v) for v in orden.values()), 2.0)
        self.assertAlmostEqual(orden[1] / pedido[1], orden[2] / pedido[2])
        self.assertEqual(orden[3], 0.0)
        self.assertEqual(orden[4], 0.0)

    def test_cero_llama_a_stop(self):
        self.desbloquear()
        self.send((0.1, 0.0, 0.0), .02)
        self.tick(.04)
        paradas = self.board.stop_motors.call_count
        self.send(ZERO, .05, explicit=True)
        self.assertEqual(self.board.stop_motors.call_count, paradas + 1)


class NodeWiring2wdTest(unittest.TestCase):
    def crear(self, **parametros):
        class FakeNode:
            overrides = {}

            def __init__(self, _name):
                self.params = {}
                self.logger = Mock()
                self.create_subscription = Mock()
                self.create_timer = Mock()
                self.create_service = Mock()

            def get_logger(self):
                return self.logger

            def declare_parameter(self, name, value):
                self.params[name] = self.overrides.get(name, value)

            def get_parameter(self, name):
                return SimpleNamespace(value=self.params[name])

            def get_clock(self):
                return SimpleNamespace(now=lambda: SimpleNamespace(
                    nanoseconds=0, to_msg=lambda: None))

            def create_publisher(self, *_):
                return Mock()

        FakeNode.overrides = parametros
        message = MagicMock
        fake = {
            'rclpy': Mock(),
            'rclpy.clock': SimpleNamespace(Clock=Mock(), ClockType=SimpleNamespace(STEADY_TIME=1)),
            'rclpy.node': SimpleNamespace(Node=FakeNode),
            'rclpy.parameter': SimpleNamespace(Parameter=object),
            'geometry_msgs.msg': SimpleNamespace(
                Twist=message, TwistStamped=message, TransformStamped=message, Vector3=message),
            'nav_msgs.msg': SimpleNamespace(Odometry=message),
            'sensor_msgs.msg': SimpleNamespace(Imu=message),
            'std_msgs.msg': SimpleNamespace(Float32=message),
            'std_srvs.srv': SimpleNamespace(Trigger=message),
            'tf2_ros': SimpleNamespace(TransformBroadcaster=Mock()),
            'serial': Mock(),
        }
        board = Mock()
        with patch.dict(sys.modules, fake):
            module = importlib.import_module('rrc_lite_ros2.rrc_lite_node')
            with patch.object(module, 'HiwonderBoard', return_value=board) as fabrica:
                try:
                    node = module.RrcLiteNode()
                except ValueError:
                    return None, fabrica, FakeNode
        return node, fabrica, FakeNode

    def test_por_defecto_es_mecanum_4wd(self):
        node, fabrica, _ = self.crear()
        fabrica.assert_called_once()
        self.assertIsInstance(node._kinematics, MecanumKinematics)
        self.assertTrue(node._kinematics.body_reversed)
        self.assertFalse(node._kinematics.mecanum)
        mensaje = node.logger.info.call_args_list
        self.assertTrue(any('traccion=4wd' in str(c) for c in mensaje))

    def test_2wd_crea_diferencial(self):
        node, fabrica, _ = self.crear(drive_mode='2wd', body_reversed=False, track_width=0.130,
                                      left_motor_id=2, left_motor_sign=-1,
                                      right_motor_id=1, right_motor_sign=1)
        fabrica.assert_called_once()
        k = node._kinematics
        self.assertIsInstance(k, DifferentialKinematics)
        self.assertEqual((k.left_id, k.left_sign, k.right_id, k.right_sign), (2, -1, 1, 1))
        self.assertEqual(k.track_width, 0.130)
        self.assertTrue(any('Cinematica 2WD' in str(c) for c in node.logger.info.call_args_list))

    def test_2wd_con_body_reversed_no_abre_placa(self):
        node, fabrica, _ = self.crear(drive_mode='2wd', body_reversed=True)
        self.assertIsNone(node)
        fabrica.assert_not_called()

    def test_2wd_con_mecanum_no_abre_placa(self):
        node, fabrica, _ = self.crear(drive_mode='2wd', body_reversed=False, mecanum_wheels=True)
        self.assertIsNone(node)
        fabrica.assert_not_called()

    def test_2wd_ids_repetidos_no_abre_placa(self):
        node, fabrica, _ = self.crear(drive_mode='2wd', body_reversed=False,
                                      left_motor_id=1, right_motor_id=1)
        self.assertIsNone(node)
        fabrica.assert_not_called()

    def test_drive_mode_invalido_no_abre_placa(self):
        node, fabrica, _ = self.crear(drive_mode='xyz')
        self.assertIsNone(node)
        fabrica.assert_not_called()


if __name__ == '__main__':
    unittest.main()
