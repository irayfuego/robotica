"""Pruebas offline de la protección RRC, sin puerto ni ROS."""
import importlib
import math
from pathlib import Path
import queue
import struct
import sys
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from rrc_lite_ros2.mecanum_kinematics import MecanumKinematics
from rrc_lite_ros2.motor_guard import MotorGuard, ZERO


def stamp(now):
    return round((100.0 + now) * 1_000_000_000)


class GuardTests(unittest.TestCase):
    def setUp(self):
        self.board = Mock()
        self.log = Mock()
        self.kinematics = MecanumKinematics(mecanum=False)
        self.guard = MotorGuard(self.board, self.kinematics, self.log, 2.0, 8.0)
        self.guard.update_imu(0.0, 0.0)

    def send(self, value, now, source=None, explicit=False):
        self.guard.command(value, stamp(now if source is None else source),
                           stamp(now), now, explicit_zero=explicit)

    def run_tick(self, now, yaw=0.0):
        self.guard.update_imu(now, yaw)
        self.guard.tick(now, stamp(now))

    def test_explicit_zero_required_and_immediate(self):
        self.send((.1, 0.0, 0.0), .01)
        self.run_tick(.02)
        self.board.set_motor_speed.assert_not_called()
        self.send(ZERO, .03)
        self.assertTrue(self.guard.locked)
        self.send(ZERO, .04, explicit=True)
        self.assertFalse(self.guard.locked)
        self.send((.1, 0.0, 0.0), .05)
        self.run_tick(.06)
        self.assertNotEqual(self.guard.applied, ZERO)
        stops = self.board.stop_motors.call_count
        self.send(ZERO, .061, explicit=True)
        self.assertEqual(self.board.stop_motors.call_count, stops + 1)
        self.assertEqual(self.guard.applied, ZERO)

    def test_stale_duplicate_and_future_do_not_extend_watchdog(self):
        self.send(ZERO, .01, explicit=True)
        self.send((.1, 0.0, 0.0), .02)
        self.run_tick(.04)
        self.send((.1, 0.0, 0.0), .23, source=.025)   # 205 ms viejo
        self.send((.1, 0.0, 0.0), .24, source=.02)    # duplicado
        self.send((.1, 0.0, 0.0), .26, source=.30)    # 40 ms futuro
        self.assertEqual(self.guard.last_command, .02)
        self.run_tick(.27)
        self.assertTrue(self.guard.locked)
        self.assertEqual(self.guard.applied, ZERO)

    def test_late_executor_callback_cannot_skip_expiry(self):
        self.send(ZERO, .01, explicit=True)
        self.send((.1, 0.0, 0.0), .02)
        self.run_tick(.04)
        self.guard.update_imu(.30, 0.0)
        self.send((.1, 0.0, 0.0), .30)
        self.assertTrue(self.guard.locked)
        self.assertEqual(self.guard.applied, ZERO)

    def test_imu_age_and_zero_must_postdate_fault(self):
        self.send(ZERO, .01, explicit=True)
        self.send((.1, 0.0, 0.0), .02)
        self.guard.tick(.04, stamp(.04))
        self.guard.tick(.151, stamp(.151))
        self.assertTrue(self.guard.locked)
        self.assertEqual(self.guard.applied, ZERO)
        self.guard.update_imu(.16, 0.0)
        self.send(ZERO, .17, source=.15, explicit=True)
        self.assertTrue(self.guard.locked)
        self.send((.1, 0.0, 0.0), .18)
        self.assertEqual(self.guard.target, ZERO)
        self.send(ZERO, .19, explicit=True)
        self.assertFalse(self.guard.locked)
        self.send((.1, 0.0, 0.0), .20)
        self.assertNotEqual(self.guard.target, ZERO)

    def test_turn_detector_stops_and_does_not_confuse_real_turn(self):
        for measured in (0.0, .4):
            self.setUp()
            self.guard.max_rps = 4.0
            self.send(ZERO, .001, explicit=True)
            for cycle in range(1, 70):
                now = cycle * .02
                self.send((0.0, 0.0, .7), now)
                self.run_tick(now, yaw=measured)
            self.assertEqual(self.guard.locked, measured == 0.0)
            if measured == 0.0:
                self.assertEqual(self.guard.applied, ZERO)
                self.assertIn('giro', self.log.call_args.args[0])

    def test_imu_invalid_and_nonfinite_order_trip(self):
        self.send(ZERO, .01, explicit=True)
        self.send((.1, 0.0, 0.0), .02)
        self.guard.update_imu(.03, math.nan)
        self.guard.tick(.03, stamp(.03))
        self.assertTrue(self.guard.locked)
        self.guard.update_imu(.04, 0.0)
        self.send(ZERO, .04, explicit=True)
        self.send((math.nan, 0.0, 0.0), .05)
        self.assertTrue(self.guard.locked)
        self.assertEqual(self.guard.applied, ZERO)

    def test_uniform_rps_cap_and_ramp_in_both_directions(self):
        self.send(ZERO, .001, explicit=True)
        previous = (0.0,) * 4
        for cycle in range(1, 65):
            now = cycle * .02
            direction = 1 if cycle < 30 else -1
            self.send(tuple(direction * v for v in (.25, 0.0, .6)), now)
            self.run_tick(now, yaw=.6)
            frame = self.board.set_motor_speed.call_args.args[0]
            current = tuple(value for _, value in frame)
            self.assertLessEqual(max(map(abs, current)), 2.0 + 1e-10)
            self.assertLessEqual(max(abs(a - b) for a, b in zip(previous, current)), .16 + 1e-10)
            previous = current
        self.assertLess(self.guard.applied[0], 0)
        self.assertAlmostEqual(self.guard.applied[2] / self.guard.applied[0], .6 / .25)

    def test_failed_write_attempts_stop_immediately_and_retries(self):
        self.send(ZERO, .01, explicit=True)
        self.send((.1, 0.0, 0.0), .02)
        self.board.set_motor_speed.side_effect = TimeoutError()
        self.board.stop_motors.side_effect = [OSError(), None]
        stops = self.board.stop_motors.call_count
        self.run_tick(.04)
        self.assertEqual(self.board.stop_motors.call_count, stops + 1)
        self.assertTrue(self.guard.stop_pending)
        self.run_tick(.06)
        self.assertEqual(self.board.stop_motors.call_count, stops + 2)
        self.assertTrue(self.guard.locked)
        self.assertFalse(self.guard.stop_pending)


class SerialTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with patch.dict(sys.modules, {'serial': Mock()}):
            cls.driver = importlib.import_module('rrc_lite_ros2.hiwonder_board')

    def test_receive_overwrites_old_imu_and_preserves_arrival(self):
        board = object.__new__(self.driver.HiwonderBoard)
        board._q_imu = queue.Queue(maxsize=1)
        board._enable_recv = True
        with patch.object(self.driver.time, 'monotonic', side_effect=[1.0, 2.0]):
            board._on_imu(struct.pack('<6f', *(1.0,) * 6))
            board._on_imu(struct.pack('<6f', *(2.0,) * 6))
        self.assertEqual(board.get_imu_sample(), (2.0, (2.0,) * 6))
        self.assertIsNone(board.get_imu_sample())

    def test_short_write_and_undrained_buffer_fail(self):
        board = object.__new__(self.driver.HiwonderBoard)
        board._lock_port = threading.Lock()
        board._write_timeout = .05
        board._port = SimpleNamespace(write=lambda payload: 0, out_waiting=1)
        with self.assertRaises(OSError):
            board.stop_motors()
        board._port.write = len
        with patch.object(self.driver.time, 'monotonic', side_effect=[1.0, 1.06]):
            with self.assertRaises(TimeoutError):
                board.stop_motors()
        board._port.out_waiting = 0
        board.stop_motors()

class NodeWiringTest(unittest.TestCase):
    def test_depth_one_steady_timer_and_zero_after_invalid_imu(self):
        class FakeNode:
            def __init__(self, _name):
                self.params = {}
                self.now = 0.0
                self.logger = Mock()
                self.create_subscription = Mock()
                self.create_timer = Mock()
                self.create_service = Mock()

            def get_logger(self):
                return self.logger

            def declare_parameter(self, name, value):
                self.params[name] = value

            def get_parameter(self, name):
                return SimpleNamespace(value=self.params[name])

            def get_clock(self):
                return SimpleNamespace(now=lambda: SimpleNamespace(
                    nanoseconds=stamp(self.now), to_msg=lambda: None))

            def create_publisher(self, *_):
                return Mock()

        from unittest.mock import MagicMock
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
            with patch.object(module, 'HiwonderBoard', return_value=board):
                node = module.RrcLiteNode()
        board.stop_motors.assert_called_once()
        self.assertEqual(node.create_subscription.call_args_list[0].args[1::2], ('cmd_vel', 1))
        self.assertIs(node.create_timer.call_args_list[0].kwargs['clock'], node._control_clock)

        def command(when, x):
            node.now = when
            sec, nanosec = divmod(stamp(when), 1_000_000_000)
            msg = SimpleNamespace(
                header=SimpleNamespace(stamp=SimpleNamespace(sec=sec, nanosec=nanosec)),
                twist=SimpleNamespace(linear=SimpleNamespace(x=x, y=0.0),
                                      angular=SimpleNamespace(z=0.0)),
            )
            node._on_cmd_vel(msg)

        with patch.object(module.time, 'monotonic', side_effect=lambda: node.now):
            board.get_imu_sample.return_value = (0.0, (0.0,) * 6)
            node._pub_imu_odom()
            command(.01, 0.0)
            command(.02, .10)
            node._pub_imu_odom()
            self.assertGreater(node._vx, 0.0)
            board.get_imu_sample.return_value = (.04, (0.0, 0.0, 0.0, 0.0, 0.0, math.nan))
            node.now = .04
            node._pub_imu_odom()
            self.assertEqual(node._vx, 0.0)
            self.assertTrue(node._motor.locked)
            self.assertEqual(board.stop_motors.call_count, 3)


class ClaudeAdditionsTests(unittest.TestCase):
    """Repetición del cero y detector de giro desactivable (integración de Claude)."""

    def setUp(self):
        self.board = Mock()
        self.guard = MotorGuard(self.board, MecanumKinematics(mecanum=False), Mock(), 7.5, 8.0)
        self.guard.update_imu(0.0, 0.0)

    def tick(self, now, yaw=0.0):
        self.guard.update_imu(now, yaw)
        self.guard.tick(now, stamp(now))

    def test_zero_is_repeated_twice_then_stops(self):
        self.guard.command(ZERO, stamp(.01), stamp(.01), .01, explicit_zero=True)
        self.assertEqual(self.board.stop_motors.call_count, 1)
        now = .02
        while now < 1.0:
            self.tick(now)
            now = round(now + .02, 3)
        self.assertEqual(self.board.stop_motors.call_count, 3)

    def test_no_repeat_while_moving(self):
        self.guard.command(ZERO, stamp(.01), stamp(.01), .01, explicit_zero=True)
        now = .02
        while now < .2:
            self.guard.command((.1, 0.0, 0.0), stamp(now), stamp(now), now)
            self.tick(now)
            now = round(now + .02, 3)
        self.assertEqual(self.board.stop_motors.call_count, 1)
        self.assertTrue(self.board.set_motor_speed.called)

    def test_failed_repeat_locks_and_retries(self):
        self.guard.command(ZERO, stamp(.01), stamp(.01), .01, explicit_zero=True)
        self.board.stop_motors.side_effect = OSError('cable')
        self.tick(.02)
        self.tick(.13)
        self.assertTrue(self.guard.locked)
        self.assertTrue(self.guard.stop_pending)

    def test_turn_check_can_be_disabled_for_stand_tests(self):
        guard = MotorGuard(self.board, MecanumKinematics(mecanum=False), Mock(), 7.5, 8.0,
                           turn_check=False)
        guard.update_imu(0.0, 0.0)
        guard.command(ZERO, stamp(.01), stamp(.01), .01, explicit_zero=True)
        now = .02
        while now < 1.5:
            guard.command((0.0, 0.0, .7), stamp(now), stamp(now), now)
            guard.update_imu(now, 0.0)
            guard.tick(now, stamp(now))
            now = round(now + .02, 3)
        self.assertFalse(guard.locked)

    def test_turn_check_enabled_locks_when_base_does_not_turn(self):
        self.guard.command(ZERO, stamp(.01), stamp(.01), .01, explicit_zero=True)
        now = .02
        while now < 1.5:
            self.guard.command((0.0, 0.0, .7), stamp(now), stamp(now), now)
            self.tick(now)
            now = round(now + .02, 3)
        self.assertTrue(self.guard.locked)

    def test_default_ceiling_keeps_teleop_speed(self):
        """Con motor_max_rps 7,5 la orden recta máxima (0,25 m/s) no se recorta."""
        kin = MecanumKinematics(mecanum=False, wheel_radius=0.0325, track_width=0.140,
                                wheelbase=0.148, rps_calib=4.10)
        peak = max(abs(v) for _, v in kin.cmd_vel_to_motor_rps(0.25, 0.0, 0.0))
        self.assertLess(peak, 7.5)
        peak_turn = max(abs(v) for _, v in kin.cmd_vel_to_motor_rps(0.25, 0.0, 0.7))
        self.assertLess(peak_turn, 7.5)
