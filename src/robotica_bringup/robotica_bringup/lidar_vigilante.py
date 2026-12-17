"""Nodo que reinicia el driver del LIDAR si se desconecta el USB (ver lidar_vigilante_logica)."""
import os
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import UInt32

from robotica_bringup.lidar_vigilante_logica import (
    LidarVigilante, enlaces_fd_proc, listar_procesos_proc, vivo_proc)


class LidarVigilanteNode(Node):
    def __init__(self):
        super().__init__('lidar_vigilante')
        self.declare_parameter('check_period_s', 2.0)
        self.declare_parameter('port', '/dev/sc_mini')
        self.declare_parameter('term_timeout_s', 5.0)
        self.declare_parameter('cooldown_s', 15.0)
        self.declare_parameter('enabled', True)
        p = self.get_parameter

        self._logica = LidarVigilante(
            time.monotonic(),
            listar_procesos=listar_procesos_proc,
            enlaces_fd=enlaces_fd_proc,
            existe=os.path.exists,
            enviar_senal=self._enviar_senal,
            vivo=vivo_proc,
            port=p('port').value,
            term_timeout_s=p('term_timeout_s').value,
            cooldown_s=p('cooldown_s').value,
            enabled=p('enabled').value)

        qos = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                         reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self._pub = self.create_publisher(UInt32, '/lidar_vigilante/reinicios', qos)
        self._publicar()
        self.create_timer(p('check_period_s').value, self._on_timer)
        self.get_logger().info(
            'lidar_vigilante listo: enabled=%s, puerto %s, revisión cada %g s'
            % (p('enabled').value, p('port').value, p('check_period_s').value))

    def _enviar_senal(self, pid, senal):
        try:
            os.kill(pid, senal)
        except ProcessLookupError:
            pass   # ya había terminado
        except OSError as exc:
            self.get_logger().error('no se pudo enviar la señal %s al pid %d: %s'
                                    % (senal, pid, exc))

    def _on_timer(self):
        antes = self._logica.reinicios
        self._logica.tick(time.monotonic())
        for nivel, texto in self._logica.pop_logs():
            if nivel == 'error':
                self.get_logger().error(texto)
            else:
                self.get_logger().warn(texto)
        if self._logica.reinicios != antes:
            self._publicar()

    def _publicar(self):
        self._pub.publish(UInt32(data=self._logica.reinicios))


def main(args=None):
    rclpy.init(args=args)
    node = LidarVigilanteNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
