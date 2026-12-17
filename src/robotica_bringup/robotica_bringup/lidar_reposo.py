"""Nodo que pausa los barridos del LIDAR en reposo y los reanuda con actividad (ver lidar_reposo_logica).

Ojo: la orden de parada del driver solo corta los datos; el motor sigue girando y el
consumo no baja (medido: 310 mA en ambos casos). Por eso viene desactivado (plazo 0).
"""
import signal
import time

import rclpy
from action_msgs.msg import GoalStatusArray
from geometry_msgs.msg import TwistStamped
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Joy, LaserScan
from std_msgs.msg import Bool, Empty, String, UInt16

from robotica_bringup.lidar_reposo_logica import (
    DetectorJoy, GIRANDO, LidarReposo, hay_movimiento, meta_activa, validar_enabled,
    validar_idle_timeout)


class LidarReposoNode(Node):
    def __init__(self):
        super().__init__('lidar_reposo')
        self.declare_parameter('enabled', True)
        self.declare_parameter('idle_timeout_s', 0.0)
        self.declare_parameter('sleep_check_s', 3.0)
        self.declare_parameter('wake_check_s', 5.0)
        self.declare_parameter('joy_axis_threshold', 0.3)
        self.declare_parameter('scan_topic', 'scan')
        p = self.get_parameter

        self._logica = LidarReposo(
            time.monotonic(), enabled=p('enabled').value,
            idle_timeout_s=p('idle_timeout_s').value,
            sleep_check_s=p('sleep_check_s').value,
            wake_check_s=p('wake_check_s').value)
        self._joy = DetectorJoy(p('joy_axis_threshold').value)
        self._metas = {}   # topic de estado de acción -> hay meta activa

        self._pub_status = self.create_publisher(UInt16, '/lidar_status', 10)
        qos_estado = QoSProfile(
            depth=1, history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._pub_estado = self.create_publisher(String, '/lidar_reposo/estado', qos_estado)

        self.create_subscription(LaserScan, p('scan_topic').value, self._on_scan,
                                 qos_profile_sensor_data)
        self.create_subscription(Joy, '/joy', self._on_joy, 10)
        # /cmd_vel/teleop lo publica teleop_twist_joy con publish_stamped_twist: true.
        # /cmd_vel/nav no se suscribe: su tipo no consta en el repo (Nav2 cubierto
        # por el estado de sus acciones).
        for topic in ('/cmd_vel', '/cmd_vel/teleop'):
            self.create_subscription(TwistStamped, topic, self._on_cmd_vel, 10)
        # Estado de acciones: QoS de acción (transient_local, fiable, profundidad 1)
        qos_accion = QoSProfile(
            depth=1, history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for topic in ('/navigate_to_pose/_action/status',
                      '/navigate_through_poses/_action/status'):
            self.create_subscription(
                GoalStatusArray, topic,
                lambda msg, t=topic: self._on_meta(t, msg), qos_accion)
        self.create_subscription(Bool, '/lidar_reposo/mantener', self._on_mantener, 10)
        self.create_subscription(Empty, '/lidar_reposo/despertar', self._on_despertar, 10)

        self.add_on_set_parameters_callback(self._on_parametros)
        self.create_timer(0.5, self._on_timer)
        self._publicar_estado()
        self.get_logger().info(
            'lidar_reposo listo: enabled=%s, reposo tras %g s sin actividad (0 = nunca)'
            % (p('enabled').value, p('idle_timeout_s').value))

    # ── Entradas ──────────────────────────────────────────────────────────
    def _on_scan(self, _msg):
        self._logica.barrido(time.monotonic())
        self._volcar()

    def _on_joy(self, msg):
        if self._joy.procesar(msg.buttons, msg.axes):
            self._logica.actividad(time.monotonic(), 'mando')

    def _on_cmd_vel(self, msg):
        t, a = msg.twist.linear, msg.twist.angular
        if hay_movimiento((t.x, t.y, t.z, a.x, a.y, a.z)):
            self._logica.actividad(time.monotonic(), 'movimiento')

    def _on_meta(self, topic, msg):
        self._metas[topic] = meta_activa(s.status for s in msg.status_list)
        self._logica.ocupado(time.monotonic(), any(self._metas.values()))

    def _on_mantener(self, msg):
        self._logica.mantener(msg.data)

    def _on_despertar(self, _msg):
        self._logica.actividad(time.monotonic(), 'petición de despertar')

    def _on_parametros(self, params):
        """enabled e idle_timeout_s se pueden cambiar en vivo; el resto, solo al arrancar."""
        cambios = []
        for par in params:
            if par.name == 'enabled':
                if par.type_ != Parameter.Type.BOOL:
                    return SetParametersResult(successful=False,
                                               reason='enabled debe ser booleano')
                ok, motivo = validar_enabled(par.value)
            elif par.name == 'idle_timeout_s':
                if par.type_ != Parameter.Type.DOUBLE:
                    return SetParametersResult(
                        successful=False, reason='idle_timeout_s debe ser un número real (p. ej. 300.0)')
                ok, motivo = validar_idle_timeout(par.value)
            elif par.name in ('sleep_check_s', 'wake_check_s', 'joy_axis_threshold', 'scan_topic'):
                return SetParametersResult(
                    successful=False,
                    reason='%s solo se puede fijar al arrancar el nodo' % par.name)
            else:
                continue
            if not ok:
                return SetParametersResult(successful=False, reason=motivo)
            cambios.append((par.name, par.value))
        # Todo validado: se aplica
        ahora = time.monotonic()
        for nombre, valor in cambios:
            if nombre == 'enabled':
                self._logica.set_enabled(ahora, valor)
            else:
                self._logica.set_idle_timeout(ahora, valor)
            self.get_logger().info('parámetro %s = %s (aplicado en vivo)' % (nombre, valor))
        return SetParametersResult(successful=True)

    # ── Salida ────────────────────────────────────────────────────────────
    def _on_timer(self):
        ordenes, _ = self._logica.tick(time.monotonic())
        for o in ordenes:
            self._enviar(o)
        self._volcar()

    def _enviar(self, orden):
        self._pub_status.publish(UInt16(data=orden))

    def _volcar(self):
        for estado, motivo in self._logica.pop_cambios():
            self.get_logger().info('%s (estado: %s)' % (motivo, estado))
            self._publicar_estado()
        for aviso in self._logica.pop_avisos():
            self.get_logger().warn(aviso)

    def _publicar_estado(self):
        self._pub_estado.publish(String(data=self._logica.estado))

    def al_cerrar(self):
        """Si el LIDAR no está girando, lo arranca una vez (mejor esfuerzo)."""
        if self._logica.estado != GIRANDO:
            try:
                self._enviar(1)
                for _ in range(3):   # dar tiempo a que salga el mensaje
                    rclpy.spin_once(self, timeout_sec=0.1)
            except Exception as exc:   # contexto ya cerrado, etc.
                print('lidar_reposo: no se pudo reenviar el arranque: %s' % exc)


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = LidarReposoNode()
    parar = []
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: parar.append(1))
    try:
        while not parar and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.2)
    finally:
        node.al_cerrar()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
