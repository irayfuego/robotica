"""Publicador puntual para el panel: say | emotion | iris r g b (0-1) | lidar_wake [espera_s]."""
import sys, time
import rclpy
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from sensor_msgs.msg import LaserScan
from std_msgs.msg import ColorRGBA, Empty, String


def lidar_wake(nodo, espera):
    """Despierta el LIDAR (/lidar_reposo/despertar) y espera hasta `espera` s a los barridos.

    Imprime SUSCRIPTORES n / BARRIDOS si|no / ESTADO x (el panel lo interpreta). Sale con
    0 salvo que nadie escuche la petición (nodo lidar_reposo ausente): 3.
    """
    visto = {'scan': False, 'estado': None}
    estado_qos = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                            reliability=ReliabilityPolicy.RELIABLE,
                            durability=DurabilityPolicy.TRANSIENT_LOCAL)
    nodo.create_subscription(LaserScan, '/scan',
                             lambda _m: visto.update(scan=True), qos_profile_sensor_data)
    nodo.create_subscription(String, '/lidar_reposo/estado',
                             lambda m: visto.update(estado=m.data), estado_qos)
    pub = nodo.create_publisher(Empty, '/lidar_reposo/despertar', 10)
    limite = time.monotonic() + 3.0   # descubrimiento DDS
    while pub.get_subscription_count() == 0 and time.monotonic() < limite:
        rclpy.spin_once(nodo, timeout_sec=0.1)
    suscriptores = pub.get_subscription_count()
    print('SUSCRIPTORES %d' % suscriptores)
    if suscriptores:
        pub.publish(Empty())
    limite = time.monotonic() + (espera if suscriptores or visto['scan'] else 0.5)
    while time.monotonic() < limite:
        rclpy.spin_once(nodo, timeout_sec=0.1)
        # Con el LIDAR ya girando basta un barrido; si estaba dormido, el estado
        # previo (en_reposo) no cuenta: hace falta un barrido nuevo.
        if visto['scan']:
            break
    print('BARRIDOS %s' % ('si' if visto['scan'] else 'no'))
    print('ESTADO %s' % (visto['estado'] or 'desconocido'))
    return 0 if suscriptores else 3


cmd = sys.argv[1]
rclpy.init()
n = Node('panel_pub')
if cmd == 'lidar_wake':
    codigo = lidar_wake(n, float(sys.argv[2]) if len(sys.argv) > 2 else 5.0)
    n.destroy_node()
    rclpy.shutdown()
    sys.exit(codigo)
if cmd == 'say':
    pub = n.create_publisher(String, '/robot/say', 10)
    msg = String(); msg.data = sys.argv[2]
elif cmd == 'emotion':
    pub = n.create_publisher(String, '/robot_eyes/emotion', 10)
    msg = String(); msg.data = sys.argv[2]
elif cmd == 'iris':
    pub = n.create_publisher(ColorRGBA, '/robot_eyes/iris_color', 10)
    msg = ColorRGBA()
    msg.r, msg.g, msg.b, msg.a = float(sys.argv[2]), float(sys.argv[3]), float(sys.argv[4]), 1.0
else:
    raise SystemExit('comando desconocido: %r' % cmd)
time.sleep(1.5)  # descubrimiento DDS
if pub.get_subscription_count() == 0:
    time.sleep(1.5)
if pub.get_subscription_count() == 0:
    print('AVISO: nadie suscrito (ojos apagados?). Publico igualmente.')
pub.publish(msg)
time.sleep(0.4)
print('publicado %s' % cmd)
