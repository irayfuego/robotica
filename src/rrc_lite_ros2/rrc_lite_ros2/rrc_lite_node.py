#!/usr/bin/env python3
"""
rrc_lite_node.py
Nodo ROS 2 principal del driver RRC Lite (Hiwonder).

Suscripciones:
    /cmd_vel           (geometry_msgs/TwistStamped)  — velocidad deseada del robot
    /gimbal/cmd        (geometry_msgs/Vector3)   — pan/tilt del gimbal (rad)

Publicaciones:
    /odom_raw          (nav_msgs/Odometry)        — odometría por integración
    /imu/data_raw      (sensor_msgs/Imu)          — datos IMU (sin fusión)
    /battery_voltage   (std_msgs/Float32)         — tensión de batería (V)
    /tf                                           — odom → base_footprint

Parámetros:
    device         (string)  /dev/ttyACM0
    baudrate       (int)     1000000
    wheelbase      (float)   0.148   # MEDIR en el robot real
    track_width    (float)   0.140   # MEDIR en el robot real
    wheel_radius   (float)   0.033   # MEDIR en el robot real
    rps_calib      (float)   4.5     # el firmware da ~22% -> compensar x4.5
    body_reversed  (bool)    True    # robot montado girado 180 (trasera=frente)
    mecanum_wheels (bool)    False   # ruedas mecanum (False = goma fija)
    drive_mode     (string)  4wd     # traccion: '4wd' (skid-steer) o '2wd' (diferencial)
    left_motor_id  (int)     2       # solo 2wd: canal de la rueda izquierda (1..4)
    left_motor_sign (int)    -1      # solo 2wd: signo de la rueda izquierda (-1 o 1)
    right_motor_id (int)     1       # solo 2wd: canal de la rueda derecha (1..4)
    right_motor_sign (int)   1       # solo 2wd: signo de la rueda derecha (-1 o 1)
    max_linear_vel (float)   0.25    m/s  (limitado para no saturar el motor)
    max_angular_vel(float)   1.5     rad/s
    gimbal_pan_id  (int)     1       servo PWM id para pan
    gimbal_tilt_id (int)     2       servo PWM id para tilt
    pan_center     (int)     1500    µs posición central pan
    tilt_center    (int)     1500    µs posición central tilt
    pan_range      (int)     500     µs — rango ±(pan_center ± pan_range)
    tilt_range     (int)     400     µs — rango ±
"""

import math
import time
import struct

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.parameter import Parameter

from geometry_msgs.msg import Twist, TwistStamped, TransformStamped, Vector3
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32
from std_srvs.srv import Trigger
from rrc_lite_ros2.avisador import Avisador
from rrc_lite_ros2.conexion_placa import abrir_placa

from tf2_ros import TransformBroadcaster

from rrc_lite_ros2.differential_kinematics import DifferentialKinematics
from rrc_lite_ros2.drive_profile import check_2wd_frame, check_drive
from rrc_lite_ros2.gyro_bias import GyroBias
from rrc_lite_ros2.hiwonder_board import HiwonderBoard
from rrc_lite_ros2.mecanum_kinematics import MecanumKinematics
from rrc_lite_ros2.motor_guard import CONTROL_PERIOD_S, IMU_MAX_AGE_S, MotorGuard, ZERO

# Covarianzas estándar para odometría mecanum (ajustar tras calibración)
_ODOM_POSE_COV = [
    1e-3, 0, 0, 0, 0, 0,
    0, 1e-3, 0, 0, 0, 0,
    0, 0, 1e6, 0, 0, 0,
    0, 0, 0, 1e6, 0, 0,
    0, 0, 0, 0, 1e6, 0,
    0, 0, 0, 0, 0, 1e3,
]
_ODOM_TWIST_COV = [
    1e-3, 0, 0, 0, 0, 0,
    0, 1e-3, 0, 0, 0, 0,
    0, 0, 1e6, 0, 0, 0,
    0, 0, 0, 1e6, 0, 0,
    0, 0, 0, 0, 1e6, 0,
    0, 0, 0, 0, 0, 1e3,
]
_G = 9.80665  # m/s²


class RrcLiteNode(Node):

    def _avisar(self, request, response):
        response.success, response.message = self._avisador.avisar()
        return response

    def __init__(self):
        super().__init__('rrc_lite_node')

        # ── Declarar parámetros ──────────────────────────────────────────────
        self.declare_parameter('device',          '/dev/ttyACM0')
        self.declare_parameter('baudrate',        1_000_000)
        self.declare_parameter('wheelbase',       0.148)
        self.declare_parameter('track_width',     0.140)
        self.declare_parameter('wheel_radius',    0.033)
        self.declare_parameter('rps_calib',       4.5)
        self.declare_parameter('body_reversed',   True)
        self.declare_parameter('mecanum_wheels',  False)
        self.declare_parameter('drive_mode',      '4wd')
        self.declare_parameter('left_motor_id',   2)
        self.declare_parameter('left_motor_sign', -1)
        self.declare_parameter('right_motor_id',  1)
        self.declare_parameter('right_motor_sign', 1)
        self.declare_parameter('gyro_scale',      1.000)
        # Sesgo del giroscopio (se estima en reposo y se resta; ver gyro_bias.py)
        self.declare_parameter('gyro_bias_auto',        True)
        self.declare_parameter('gyro_bias_warmup_s',    2.0)
        self.declare_parameter('gyro_bias_init_s',      3.0)
        self.declare_parameter('gyro_bias_still_s',     1.0)
        self.declare_parameter('gyro_bias_max_dev_dps', 1.0)
        self.declare_parameter('gyro_bias_tau_s',       20.0)
        self.declare_parameter('max_linear_vel',  0.25)
        self.declare_parameter('max_angular_vel', 1.5)
        self.declare_parameter('motor_max_rps', 4.0)
        self.declare_parameter('motor_accel_rps_s', 8.0)
        self.declare_parameter('motor_turn_stall_check', True)
        self.declare_parameter('gimbal_pan_id',   1)
        self.declare_parameter('gimbal_tilt_id',  2)
        self.declare_parameter('pan_center',      1500)
        self.declare_parameter('tilt_center',     1500)
        self.declare_parameter('pan_range',       500)
        self.declare_parameter('tilt_range',      400)
        self.declare_parameter('odom_frame',      'odom')
        self.declare_parameter('base_frame',      'base_footprint')
        self.declare_parameter('imu_frame',       'imu_link')
        # Si hay EKF (robot_localization) publicando odom->base, este nodo NO
        # debe publicar tambien esa TF (doble publicador = TF inestable).
        self.declare_parameter('publish_odom_tf', True)

        device      = self.get_parameter('device').value
        baudrate    = self.get_parameter('baudrate').value
        wheelbase   = self.get_parameter('wheelbase').value
        track_width = self.get_parameter('track_width').value
        wheel_rad   = self.get_parameter('wheel_radius').value
        rps_calib   = self.get_parameter('rps_calib').value
        body_rev    = self.get_parameter('body_reversed').value
        self._max_v = self.get_parameter('max_linear_vel').value
        self._max_w = self.get_parameter('max_angular_vel').value
        max_rps = self.get_parameter('motor_max_rps').value
        accel_rps_s = self.get_parameter('motor_accel_rps_s').value
        limits = (max_rps, accel_rps_s, wheel_rad, track_width, wheelbase,
                  rps_calib, self._max_v, self._max_w)
        if not all(math.isfinite(value) and value > 0 for value in limits):
            raise ValueError('Los límites y dimensiones motrices deben ser positivos y finitos')
        # La cinemática se construye y valida ANTES de abrir la placa: una
        # configuración mala nunca debe abrir el puerto.
        mecanum = self.get_parameter('mecanum_wheels').value
        drive_mode = self.get_parameter('drive_mode').value
        if drive_mode == '2wd':
            check_drive(drive_mode)
            check_2wd_frame(body_rev, mecanum)
            left = (self.get_parameter('left_motor_id').value,
                    self.get_parameter('left_motor_sign').value)
            right = (self.get_parameter('right_motor_id').value,
                     self.get_parameter('right_motor_sign').value)
            self._kinematics = DifferentialKinematics(track_width, wheel_rad, rps_calib,
                                                      left, right)
            kinematics_log = (
                f'Cinematica 2WD: izq=M{left[0]}({left[1]:+d}) der=M{right[0]}({right[1]:+d}) '
                f'via={track_width:.3f} rps_calib={rps_calib}  '
                f'max_v={self._max_v}  max_w={self._max_w}')
        else:
            check_drive(drive_mode)
            self._kinematics = MecanumKinematics(wheelbase, track_width, wheel_rad,
                                                 rps_calib=rps_calib,
                                                 body_reversed=body_rev,
                                                 mecanum=mecanum)
            kinematics_log = (
                f'Cinematica: rps_calib={rps_calib}  body_reversed={body_rev}  mecanum={mecanum}  '
                f'max_v={self._max_v}  max_w={self._max_w}  traccion=4wd')
        self._pan_id    = self.get_parameter('gimbal_pan_id').value
        self._tilt_id   = self.get_parameter('gimbal_tilt_id').value
        self._pan_c     = self.get_parameter('pan_center').value
        self._tilt_c    = self.get_parameter('tilt_center').value
        self._pan_r     = self.get_parameter('pan_range').value
        self._tilt_r    = self.get_parameter('tilt_range').value
        self._odom_fr   = self.get_parameter('odom_frame').value
        self._base_fr   = self.get_parameter('base_frame').value
        self._imu_fr    = self.get_parameter('imu_frame').value
        self._publish_odom_tf = self.get_parameter('publish_odom_tf').value

        # ── Hardware ─────────────────────────────────────────────────────────
        self.get_logger().info(f'Conectando a placa Hiwonder en {device}...')
        try:
            # Espera a la placa si se enciende después de la Pi (antes el nodo moría).
            self._board = abrir_placa(device, baudrate, self.get_logger(), HiwonderBoard)
            self._board.stop_motors()
            self._board.enable_reception()
            self._board.set_buzzer(1800, 0.05, 0.01, 2)   # beep de arranque
            self.get_logger().info('✅ Placa Hiwonder conectada')
        except Exception as e:
            self.get_logger().error(f'❌ Error al conectar con la placa: {e}')
            raise

        self._avisador = Avisador(self._board)
        self._servicio_aviso = self.create_service(Trigger, '/robot/avisar', self._avisar)

        self._gyro_scale = float(self.get_parameter('gyro_scale').value)
        self._gyro_bias = GyroBias(
            auto=self.get_parameter('gyro_bias_auto').value,
            warmup_s=self.get_parameter('gyro_bias_warmup_s').value,
            init_s=self.get_parameter('gyro_bias_init_s').value,
            still_s=self.get_parameter('gyro_bias_still_s').value,
            max_dev_dps=self.get_parameter('gyro_bias_max_dev_dps').value,
            tau_s=self.get_parameter('gyro_bias_tau_s').value)
        self.get_logger().info(kinematics_log)

        # ── Estado odometría ──────────────────────────────────────────────────
        self._x   = 0.0
        self._y   = 0.0
        self._yaw = 0.0
        self._vx  = 0.0
        self._vy  = 0.0
        self._wz  = 0.0
        turn_check = bool(self.get_parameter('motor_turn_stall_check').value)
        if not turn_check:
            self.get_logger().warning(
                'Detector de giro bloqueado DESACTIVADO (solo para pruebas con las ruedas en el aire).')
        self._motor = MotorGuard(self._board, self._kinematics, self.get_logger().warning,
                                 max_rps, accel_rps_s, turn_check=turn_check)

        # ── TF broadcaster ────────────────────────────────────────────────────
        self._tf_pub = TransformBroadcaster(self)

        # ── Publicadores ──────────────────────────────────────────────────────
        self._odom_pub    = self.create_publisher(Odometry, 'odom_raw',       5)
        self._imu_pub     = self.create_publisher(Imu,      'imu/data_raw',   5)
        self._battery_pub = self.create_publisher(Float32,  'battery_voltage', 1)

        # ── Suscriptores ──────────────────────────────────────────────────────
        self.create_subscription(TwistStamped, 'cmd_vel', self._on_cmd_vel, 1)
        self.create_subscription(Vector3, 'gimbal/cmd', self._on_gimbal,   10)

        # ── Timers ───────────────────────────────────────────────────────────
        self._dt = CONTROL_PERIOD_S
        self._control_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(self._dt, self._pub_imu_odom, clock=self._control_clock)
        self.create_timer(1.0, self._pub_battery)

        self.get_logger().info('rrc_lite_node iniciado ✅')

    # ── Callbacks de suscripción ──────────────────────────────────────────────
    def _on_cmd_vel(self, msg: TwistStamped):
        raw = (msg.twist.linear.x, msg.twist.linear.y, msg.twist.angular.z)
        now = time.monotonic()
        ros_ns = self.get_clock().now().nanoseconds
        if not all(math.isfinite(value) for value in raw):
            self._motor.fault('orden no finita', ros_ns)
        else:
            vx = max(-self._max_v, min(self._max_v, raw[0]))
            vy = max(-self._max_v, min(self._max_v, raw[1])) if self._kinematics.mecanum else 0.0
            wz = max(-self._max_w, min(self._max_w, raw[2]))
            stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            self._motor.command((vx, vy, wz), stamp, ros_ns, now, explicit_zero=(raw == ZERO))
        self._vx, self._vy, self._wz = self._motor.applied

    def _on_gimbal(self, msg: Vector3):
        """
        Mueve el gimbal.
        msg.x = pan  (rad)  — se convierte a µs
        msg.y = tilt (rad)  — se convierte a µs
        """
        pan_us  = int(self._pan_c  + (msg.x / math.pi) * self._pan_r)
        tilt_us = int(self._tilt_c + (msg.y / math.pi) * self._tilt_r)
        pan_us  = max(self._pan_c  - self._pan_r,  min(self._pan_c  + self._pan_r,  pan_us))
        tilt_us = max(self._tilt_c - self._tilt_r, min(self._tilt_c + self._tilt_r, tilt_us))
        try:
            self._board.pwm_servo_set_position(0.1, [
                [self._pan_id, pan_us],
                [self._tilt_id, tilt_us],
            ])
        except (OSError, ValueError) as exc:
            self._motor.fault(f'fallo serie del gimbal: {exc}', self.get_clock().now().nanoseconds)
            self._vx, self._vy, self._wz = self._motor.applied

    # ── Publicación periódica ─────────────────────────────────────────────────
    def _pub_imu_odom(self):
        ros_now = self.get_clock().now()
        now = ros_now.to_msg()
        control_now = time.monotonic()

        # ── IMU ──────────────────────────────────────────────────────────────
        try:
            sample = self._board.get_imu_sample()
        except struct.error:
            self._motor.update_imu(control_now, math.nan)
            sample = None
        if sample is not None:
            received_at, imu_data = sample
            if not all(math.isfinite(value) for value in imu_data):
                self._motor.update_imu(received_at, math.nan)
                sample = None
            elif time.monotonic() - received_at > IMU_MAX_AGE_S:
                sample = None

        imu_msg = None
        if sample is not None:
            ax, ay, az, gx, gy, gz = imu_data
            # Sesgo del gyro: se estima en reposo (ordenes vx/vy/wz == 0)
            moving = self._motor.target != ZERO or self._motor.applied != ZERO
            if self._gyro_bias.update(received_at, (gx, gy, gz), moving):
                bx, by, bz = self._gyro_bias.bias
                self.get_logger().info(
                    f'Sesgo giroscopio (°/s): x={bx:.4f} y={by:.4f} z={bz:.4f}')
            bx, by, bz = self._gyro_bias.bias
            imu_msg = Imu()
            imu_msg.header.stamp    = now
            imu_msg.header.frame_id = self._imu_fr
            imu_msg.linear_acceleration.x = ax * _G
            imu_msg.linear_acceleration.y = ay * _G
            imu_msg.linear_acceleration.z = az * _G
            gs = self._gyro_scale
            imu_msg.angular_velocity.x = math.radians(gx - bx) * gs
            imu_msg.angular_velocity.y = math.radians(gy - by) * gs
            imu_msg.angular_velocity.z = math.radians(gz - bz) * gs
            imu_msg.orientation_covariance[0] = -1.0  # orientación no disponible
            imu_msg.angular_velocity_covariance = [
                0.01, 0, 0, 0, 0.01, 0, 0, 0, 0.01]
            imu_msg.linear_acceleration_covariance = [
                0.001, 0, 0, 0, 0.001, 0, 0, 0, 0.004]
            self._motor.update_imu(received_at, imu_msg.angular_velocity.z)

        self._motor.tick(time.monotonic(), ros_now.nanoseconds)
        self._vx, self._vy, self._wz = self._motor.applied
        if imu_msg is not None:
            self._imu_pub.publish(imu_msg)

        # ── Odometría por integración de velocidad ───────────────────────────
        delta_x   = (self._vx * math.cos(self._yaw) -
                     self._vy * math.sin(self._yaw)) * self._dt
        delta_y   = (self._vx * math.sin(self._yaw) +
                     self._vy * math.cos(self._yaw)) * self._dt
        delta_yaw = self._wz * self._dt

        self._x   += delta_x
        self._y   += delta_y
        self._yaw += delta_yaw

        # Quaternion (solo yaw)
        qz = math.sin(self._yaw / 2.0)
        qw = math.cos(self._yaw / 2.0)

        # TF
        tf = TransformStamped()
        tf.header.stamp       = now
        tf.header.frame_id    = self._odom_fr
        tf.child_frame_id     = self._base_fr
        tf.transform.translation.x = self._x
        tf.transform.translation.y = self._y
        tf.transform.translation.z = 0.0
        tf.transform.rotation.z = qz
        tf.transform.rotation.w = qw
        if self._publish_odom_tf:
            self._tf_pub.sendTransform(tf)

        # Odometry msg
        odom = Odometry()
        odom.header.stamp    = now
        odom.header.frame_id = self._odom_fr
        odom.child_frame_id  = self._base_fr
        odom.pose.pose.position.x    = self._x
        odom.pose.pose.position.y    = self._y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x    = self._vx
        odom.twist.twist.linear.y    = self._vy
        odom.twist.twist.angular.z   = self._wz
        odom.pose.covariance  = _ODOM_POSE_COV
        odom.twist.covariance = _ODOM_TWIST_COV
        self._odom_pub.publish(odom)

    def _pub_battery(self):
        mv = self._board.get_battery()
        if mv is not None:
            msg = Float32()
            msg.data = mv / 1000.0   # mV → V
            self._battery_pub.publish(msg)

    def destroy_node(self):
        try:
            self._motor.fault('cierre del nodo', self._motor.last_stamp)
        finally:
            super().destroy_node()


def main(args=None):
    # Import local: las pruebas sustituyen rclpy por un modulo simulado.
    from rclpy.executors import ExternalShutdownException
    rclpy.init(args=args)
    try:
        node = RrcLiteNode()
    except (KeyboardInterrupt, ExternalShutdownException):
        rclpy.try_shutdown()   # parado mientras esperaba a la placa
        return
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass   # SIGINT de launch: rclpy ya cerro el contexto
    finally:
        node.destroy_node()     # manda la parada a la placa
        rclpy.try_shutdown()    # sin error si el contexto ya estaba cerrado


if __name__ == '__main__':
    main()
