#!/usr/bin/env python3
"""Simulador diferencial 2D: el robot obedece /cmd_vel dentro de un mundo inventado.

Publica /scan, /odom, TF odom->base_footprint (con ruido y deriva, para que el
SLAM tenga trabajo) y la verdad en /sim/verdad y /sim/estado.

SOLO para el dominio de ensayos: ROS_DOMAIN_ID=77 y discovery LOCALHOST.
"""
import json
import math
import os
import signal
import sys

if (os.environ.get('ROS_DOMAIN_ID') != '77'
        or os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE') != 'LOCALHOST'):
    sys.exit('sim_diferencial: requiere ROS_DOMAIN_ID=77 y '
             'ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST (nunca el dominio del robot real)')

import time  # noqa: E402

import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from geometry_msgs.msg import PoseStamped, TransformStamped, TwistStamped  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402
from rclpy.executors import ExternalShutdownException  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402
from rclpy.signals import SignalHandlerOptions  # noqa: E402
from sensor_msgs.msg import LaserScan  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from tf2_ros import TransformBroadcaster  # noqa: E402

try:
    from robotica_bringup.sim_mundo import BaseDiferencial, Mundo, envolver, integrar
except ImportError:  # ejecucion suelta desde el directorio del fichero
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from sim_mundo import BaseDiferencial, Mundo, envolver, integrar  # noqa: E402


def quat_yaw(th):
    return 0.0, 0.0, math.sin(th / 2.0), math.cos(th / 2.0)


class SimDiferencial(Node):
    def __init__(self):
        super().__init__('sim_diferencial')
        P = self.declare_parameter
        P('mundo', '')
        P('x0', float('nan'))
        P('y0', float('nan'))
        P('yaw0_deg', float('nan'))
        P('laser_x', 0.0)
        P('laser_y', 0.0)
        P('laser_yaw', 1.5708)
        P('n_rayos', 400)
        P('rango_max', 10.0)
        P('range_min', 0.10)
        P('ruido_scan', 0.01)
        P('prob_hueco', 0.05)
        P('ruido_odom_v', 0.02)
        P('ruido_odom_w', 0.03)
        # Sesgo sistemático (como una calibración imperfecta): la odometría cree que
        # avanza/gira esta fracción de más (negativo: de menos).
        P('sesgo_odom_v', 0.01)
        P('sesgo_odom_w', -0.03)
        P('max_v', 0.25)
        P('max_w', 1.5)
        P('acc_v', 0.5)
        P('acc_w', 2.0)
        P('cmd_timeout', 0.5)
        P('radio_colision', 0.17)
        P('semilla', 7)

        def g(nombre):
            return self.get_parameter(nombre).value

        ruta = g('mundo')
        if not ruta:
            raise ValueError("parametro 'mundo' obligatorio (ruta al YAML del mundo)")
        self.mundo = Mundo.desde_yaml(ruta)
        ini = self.mundo.inicio
        x0, y0, yaw0 = g('x0'), g('y0'), g('yaw0_deg')
        self.x = ini[0] if math.isnan(x0) else float(x0)
        self.y = ini[1] if math.isnan(y0) else float(y0)
        self.th = ini[2] if math.isnan(yaw0) else math.radians(float(yaw0))

        self.laser = (float(g('laser_x')), float(g('laser_y')), float(g('laser_yaw')))
        self.n_rayos = int(g('n_rayos'))
        self.rango_max = float(g('rango_max'))
        self.range_min = float(g('range_min'))
        self.ruido_scan = float(g('ruido_scan'))
        self.prob_hueco = float(g('prob_hueco'))
        self.ruido_v = float(g('ruido_odom_v'))
        self.ruido_w = float(g('ruido_odom_w'))
        self.sesgo_v = float(g('sesgo_odom_v'))
        self.sesgo_w = float(g('sesgo_odom_w'))
        self.radio = float(g('radio_colision'))
        self.rng = np.random.default_rng(int(g('semilla')))
        self.base = BaseDiferencial(g('max_v'), g('max_w'), g('acc_v'), g('acc_w'),
                                    g('cmd_timeout'))

        # Odometria: arranca en (0, 0, 0) y deriva por ruido multiplicativo.
        self.ox = self.oy = self.oth = 0.0
        self.v_med = self.w_med = 0.0
        self.v_real = self.w_real = 0.0

        # Contadores / estado
        self.choques = 0
        self.en_contacto = False
        self.distancia = 0.0
        self.ordenes_viejas = 0          # sello 0 o con más de 0,5 s (la base real las rechaza)
        self.ordenes_sello_cero = 0
        self.ordenes_viejas_moviendo = 0  # viejas que además piden moverse
        self.edad_max_s = 0.0
        self.t_fis = time.monotonic()
        self.instantanea = None      # (stamp, x, y, th) verdad en el ultimo TF publicado

        if self.mundo.choca(self.x, self.y, self.radio):
            self.get_logger().warn('La pose inicial ya esta en colision (radio %.2f)' % self.radio)

        qos_scan = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                              history=HistoryPolicy.KEEP_LAST, depth=10)
        self.tfb = TransformBroadcaster(self)
        self.pub_odom = self.create_publisher(Odometry, '/odom', 10)
        self.pub_scan = self.create_publisher(LaserScan, '/scan', qos_scan)
        self.pub_verdad = self.create_publisher(PoseStamped, '/sim/verdad', 10)
        self.pub_estado = self.create_publisher(String, '/sim/estado', 10)
        self.create_subscription(TwistStamped, '/cmd_vel', self.on_cmd, 1)

        self.create_timer(0.02, self.tick_fisica)
        self.create_timer(1.0 / 30.0, self.tick_odom)
        self.create_timer(0.1, self.tick_scan)
        self.create_timer(0.1, self.tick_verdad)
        self.create_timer(1.0, self.tick_estado)
        self.get_logger().info(
            'sim_diferencial listo: mundo=%s (%s) inicio=(%.2f, %.2f, %.1f deg)'
            % (ruta, self.mundo.tipo, self.x, self.y, math.degrees(self.th)))

    # -- entrada ------------------------------------------------------------
    def on_cmd(self, msg):
        ahora = self.get_clock().now().nanoseconds * 1e-9
        sello = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if sello == 0.0:
            self.ordenes_sello_cero += 1
        else:
            self.edad_max_s = max(self.edad_max_s, ahora - sello)
        if sello == 0.0 or ahora - sello > 0.5:
            self.ordenes_viejas += 1
            if abs(msg.twist.linear.x) > 1e-6 or abs(msg.twist.angular.z) > 1e-6:
                self.ordenes_viejas_moviendo += 1
        self.base.orden(msg.twist.linear.x, msg.twist.angular.z, time.monotonic())

    # -- fisica (50 Hz) -----------------------------------------------------
    def tick_fisica(self):
        t = time.monotonic()
        dt = min(max(t - self.t_fis, 1e-3), 0.1)
        self.t_fis = t
        v, w = self.base.paso(dt, t)
        nx, ny, nth = integrar(self.x, self.y, self.th, v, w, dt)
        if self.mundo.choca(nx, ny, self.radio):
            if not self.en_contacto:
                self.en_contacto = True
                self.choques += 1
                self.get_logger().warn(
                    'CHOQUE #%d en (%.2f, %.2f) con v=%.2f w=%.2f'
                    % (self.choques, self.x, self.y, v, w))
            self.base.parar()
            v = w = 0.0
        else:
            self.en_contacto = False
            self.distancia += math.hypot(nx - self.x, ny - self.y)
            self.x, self.y, self.th = nx, ny, nth
        self.v_real, self.w_real = v, w
        # Odometria con ruido multiplicativo sobre las velocidades reales.
        self.v_med = v * (1.0 + self.sesgo_v + self.rng.normal(0.0, self.ruido_v))
        self.w_med = w * (1.0 + self.sesgo_w + self.rng.normal(0.0, self.ruido_w))
        self.ox, self.oy, self.oth = integrar(self.ox, self.oy, self.oth,
                                              self.v_med, self.w_med, dt)

    # -- odometria / TF (30 Hz) ---------------------------------------------
    def tick_odom(self):
        stamp = self.get_clock().now().to_msg()
        self.instantanea = (stamp, self.x, self.y, self.th)
        qx, qy, qz, qw = quat_yaw(self.oth)

        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id = 'odom'
        tf.child_frame_id = 'base_footprint'
        tf.transform.translation.x = self.ox
        tf.transform.translation.y = self.oy
        tf.transform.rotation.x, tf.transform.rotation.y = qx, qy
        tf.transform.rotation.z, tf.transform.rotation.w = qz, qw
        self.tfb.sendTransform(tf)

        od = Odometry()
        od.header.stamp = stamp
        od.header.frame_id = 'odom'
        od.child_frame_id = 'base_footprint'
        od.pose.pose.position.x = self.ox
        od.pose.pose.position.y = self.oy
        od.pose.pose.orientation.x, od.pose.pose.orientation.y = qx, qy
        od.pose.pose.orientation.z, od.pose.pose.orientation.w = qz, qw
        od.twist.twist.linear.x = self.v_med
        od.twist.twist.angular.z = self.w_med
        od.pose.covariance[0] = od.pose.covariance[7] = 1e-3
        od.pose.covariance[35] = 1e-2
        od.twist.covariance[0] = 1e-3
        od.twist.covariance[35] = 1e-2
        self.pub_odom.publish(od)

    # -- LIDAR (10 Hz) ------------------------------------------------------
    def tick_scan(self):
        if self.instantanea is None:
            return
        stamp, x, y, th = self.instantanea
        lx0, ly0, lyaw = self.laser
        c, s = math.cos(th), math.sin(th)
        lx = x + c * lx0 - s * ly0
        ly = y + s * lx0 + c * ly0
        r = self.mundo.trazar(lx, ly, th + lyaw, self.n_rayos, self.rango_max)
        fin = np.isfinite(r)
        r = np.where(fin, r + self.rng.normal(0.0, self.ruido_scan, size=r.shape), np.inf)
        r[self.rng.random(r.shape) < self.prob_hueco] = np.inf
        r[(r < self.range_min) | (r > self.rango_max)] = np.inf

        sc = LaserScan()
        sc.header.stamp = stamp
        sc.header.frame_id = 'laser_link'
        sc.angle_min = 0.0
        sc.angle_increment = 2.0 * math.pi / self.n_rayos
        sc.angle_max = sc.angle_min + (self.n_rayos - 1) * sc.angle_increment
        sc.time_increment = 0.0
        sc.scan_time = 0.1
        sc.range_min = self.range_min
        sc.range_max = self.rango_max
        sc.ranges = r.astype(np.float32).tolist()
        self.pub_scan.publish(sc)

    # -- verdad / estado ----------------------------------------------------
    def tick_verdad(self):
        p = PoseStamped()
        p.header.stamp = self.get_clock().now().to_msg()
        p.header.frame_id = 'mundo'
        p.pose.position.x = self.x
        p.pose.position.y = self.y
        _, _, p.pose.orientation.z, p.pose.orientation.w = quat_yaw(self.th)
        self.pub_verdad.publish(p)

    def tick_estado(self):
        est = {'t': self.get_clock().now().nanoseconds * 1e-9,
               'x': round(self.x, 4), 'y': round(self.y, 4),
               'yaw': round(envolver(self.th), 4),
               'choques': self.choques,
               'distancia_m': round(self.distancia, 3),
               'ordenes_viejas': self.ordenes_viejas,
               'ordenes_sello_cero': self.ordenes_sello_cero,
               'ordenes_viejas_moviendo': self.ordenes_viejas_moviendo,
               'edad_max_s': round(self.edad_max_s, 3),
               'v': round(self.v_real, 4), 'w': round(self.w_real, 4)}
        self.pub_estado.publish(String(data=json.dumps(est)))


def main(args=None):
    # Sin el manejador de rclpy: con él, el contexto se invalida en cuanto llega la señal y
    # un temporizador ya despachado falla al publicar («publisher's context is invalid»).
    # SIGINT explícito: en segundo plano desde un shell no interactivo llega ignorado.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    nodo = None
    codigo = 0
    try:
        nodo = SimDiferencial()
        rclpy.spin(nodo)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except (ValueError, OSError, KeyError) as e:
        print('sim_diferencial: error de configuracion: %s' % e, file=sys.stderr)
        codigo = 2
    finally:
        if nodo is not None:
            nodo.destroy_node()
        rclpy.try_shutdown()
    if codigo:
        sys.exit(codigo)


if __name__ == '__main__':
    main()
