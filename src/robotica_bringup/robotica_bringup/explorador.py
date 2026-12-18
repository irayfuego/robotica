#!/usr/bin/env python3
"""Nodo `explorador`: exploración autónoma por fronteras sobre Nav2.

Lee /map (SLAM), elige fronteras alcanzables (explorador_logica), manda metas a
`navigate_to_pose` y vuelve al punto de salida. NUNCA publica velocidades: solo
metas a Nav2 (la parada de seguridad sigue siendo la de Nav2 / twist_mux).

Servicios (std_srvs/Trigger): /explorador/iniciar, /explorador/cancelar, /explorador/volver
Pose: /pose de slam_toolbox (solo cambia al procesar un scan, cada ~0,15 m o ~9°). No hay un
receptor de TF permanente: en la Pi, deserializar en Python los ~80 mensajes/s de /tf cuesta
~25 % de un núcleo. La TF map->base_footprint solo se consulta un momento cuando falta la pose
o al iniciar (para fijar bien la casa).
Estado: /explorador/estado (std_msgs/String JSON, transient_local), 1 Hz y en cada cambio.
"""
import json
import math
import signal

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

from robotica_bringup.explorador_logica import (
    ACTIVOS, INACTIVO, VOLVIENDO, MaquinaExploracion, Parametros, Rejilla,
)

# nombre -> valor por defecto (los mismos nombres que Parametros)
PARAMS_DEFECTO = {
    'radio_robot': 0.20, 'margen': 0.04, 'umbral_libre': 25, 'umbral_ocupado': 65,
    'min_frontera_celdas': 8, 'alcance_sensor': 2.5, 'escala_m': 3.0,
    'radio_lista_negra': 0.5, 'dist_min_meta': 0.4, 'timeout_meta_s': 90.0,
    'sin_progreso_s': 30.0, 'replanificar_s': 5.0, 'tiempo_max_s': 900.0,
    'distancia_max_m': 100.0, 'factor_reserva': 1.3, 'volver_al_final': True,
}


def yaw_de_cuaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Explorador(Node):
    def __init__(self):
        super().__init__('explorador')
        for nombre, valor in PARAMS_DEFECTO.items():
            self.declare_parameter(nombre, valor)
        self.declare_parameter('autoarranque', False)
        self.declare_parameter('frame_mapa', 'map')
        self.declare_parameter('frame_base', 'base_footprint')
        # Gestor de ciclo de vida de Nav2: hasta que diga que está activo, la acción
        # navigate_to_pose existe pero rechaza las metas (pasa al arrancar).
        self.declare_parameter('gestor_nav2', 'lifecycle_manager_navigation')

        self.frame_mapa = self.get_parameter('frame_mapa').value
        self.frame_base = self.get_parameter('frame_base').value
        self.autoarranque = bool(self.get_parameter('autoarranque').value)
        self._auto_hecho = False

        p = Parametros(**{n: self.get_parameter(n).value for n in PARAMS_DEFECTO})
        # los enteros pueden llegar como int/float según el YAML
        p.umbral_libre = int(p.umbral_libre)
        p.umbral_ocupado = int(p.umbral_ocupado)
        p.min_frontera_celdas = int(p.min_frontera_celdas)
        self.maq = MaquinaExploracion(p)

        # QoS: mapa y estado "latched"
        qos_latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self._on_mapa, qos_latched)
        self.pub_estado = self.create_publisher(String, '/explorador/estado', qos_latched)

        self.create_subscription(PoseWithCovarianceStamped, '/pose', self._on_pose_slam, 10)
        self.tf_buffer = Buffer()
        self.tf_listener = None          # se crea solo cuando hace falta (ver _pedir_tf)
        self._tf_hasta = 0.0
        self._iniciar_pendiente = False  # iniciar en cuanto llegue la pose por TF

        self.cliente = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        gestor = self.get_parameter('gestor_nav2').value
        self.cli_activo = self.create_client(Trigger, '/%s/is_active' % gestor.strip('/'))
        self._nav2_activo = False
        self._consulta_activo = None
        self._gen = 0            # generación de meta: ignora callbacks de metas obsoletas
        self._goal = None        # {'gen', 'handle', 'cancelar'}

        self.create_service(Trigger, '/explorador/iniciar', self._srv_iniciar)
        self.create_service(Trigger, '/explorador/cancelar', self._srv_cancelar)
        self.create_service(Trigger, '/explorador/volver', self._srv_volver)

        self._pose = None
        self._tiene_mapa = False
        self._ultimo_estado_pub = None
        self.create_timer(0.2, self._on_pose_tf)  # 5 Hz, solo hace algo si se pidió TF
        self._pedir_tf(30.0)                      # pose inicial
        self.create_timer(1.0, self._on_tick)     # 1 Hz
        self.get_logger().info('Explorador listo (estado inactivo). Servicios en /explorador/*')
        self._publicar_estado()

    # ------------------------------------------------------------------ util
    def _ahora(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _publicar_estado(self):
        d = self.maq.estado_dict()
        d['servidor_nav2'] = bool(self.cliente.server_is_ready())
        d['nav2_activo'] = self._nav2_activo
        d['escuchando_tf'] = self.tf_listener is not None
        d['tiene_mapa'] = self._tiene_mapa
        d['tiene_pose'] = self._pose is not None
        msg = String()
        msg.data = json.dumps(d, ensure_ascii=False)
        self.pub_estado.publish(msg)
        self._ultimo_estado_pub = (self.maq.estado, self.maq.motivo)

    # ------------------------------------------------------------------ entradas
    def _on_mapa(self, msg):
        info = msg.info
        o = info.origin
        try:
            rej = Rejilla.desde_occupancy(
                info.width, info.height, info.resolution,
                o.position.x, o.position.y, msg.data, yaw_de_cuaternion(o.orientation))
        except ValueError as e:
            self.get_logger().warn('Mapa ignorado: %s' % e, throttle_duration_sec=10.0)
            return
        self._tiene_mapa = True
        self.maq.nuevo_mapa(rej)

    def _nueva_pose(self, x, y, yaw):
        self._pose = (x, y, yaw)
        self._ejecutar(self.maq.pose(x, y, yaw, self._ahora()))

    def _on_pose_slam(self, msg):
        if msg.header.frame_id and msg.header.frame_id != self.frame_mapa:
            return
        p = msg.pose.pose
        self._nueva_pose(p.position.x, p.position.y, yaw_de_cuaternion(p.orientation))

    def _pedir_tf(self, segundos):
        """Escucha /tf durante `segundos` (o hasta conseguir la pose) y luego lo deja."""
        self._tf_hasta = max(self._tf_hasta, self._ahora() + segundos)
        if self.tf_listener is None:
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)

    def _soltar_tf(self):
        if self.tf_listener is not None:
            try:
                self.tf_listener.unregister()
            except Exception as e:
                self.get_logger().warn('Soltar TF: %s' % e)
            self.tf_listener = None

    def _on_pose_tf(self):
        if self.tf_listener is None:
            return
        try:
            tf = self.tf_buffer.lookup_transform(self.frame_mapa, self.frame_base, Time())
        except Exception:
            if self._ahora() > self._tf_hasta:
                self._soltar_tf()
                if self._iniciar_pendiente:
                    self._iniciar_pendiente = False
                    self.get_logger().warn('No se pudo iniciar: sin TF %s -> %s'
                                           % (self.frame_mapa, self.frame_base))
            return
        tr = tf.transform.translation
        self._nueva_pose(tr.x, tr.y, yaw_de_cuaternion(tf.transform.rotation))
        self._soltar_tf()
        if self._iniciar_pendiente:
            self._iniciar_pendiente = False
            ok, msg = self._iniciar(self._ahora())
            self.get_logger().info('Inicio diferido: %s' % msg)

    def _consultar_nav2_activo(self):
        """Pregunta (asíncrono) al gestor de Nav2 si sus nodos están activos."""
        if self._consulta_activo is not None or not self.cli_activo.service_is_ready():
            return
        fut = self.cli_activo.call_async(Trigger.Request())
        self._consulta_activo = fut

        def hecho(f):
            self._consulta_activo = None
            try:
                activo = bool(f.result().success)
            except Exception:
                activo = False
            if activo != self._nav2_activo:
                self.get_logger().info('Nav2 %s' % ('activo' if activo else 'inactivo'))
            self._nav2_activo = activo
        fut.add_done_callback(hecho)

    def _on_tick(self):
        t = self._ahora()
        if not self._nav2_activo:
            self._consultar_nav2_activo()
        if (self.autoarranque and not self._auto_hecho and self.maq.estado == INACTIVO
                and self._tiene_mapa and self._pose is not None
                and self._nav2_activo and self.cliente.server_is_ready()):
            self._auto_hecho = True
            self.get_logger().info('Autoarranque: mapa, TF y Nav2 disponibles')
            self._iniciar_pendiente = True       # arranca con la pose exacta de TF
            self._pedir_tf(10.0)
        motivo = self._motivo_cancelacion_tick(t)
        self._ejecutar(self.maq.tick(t), motivo_cancelacion=motivo)
        self._publicar_estado()

    # ------------------------------------------------------------------ servicios
    def _iniciar(self, t):
        """Devuelve (ok, mensaje)."""
        if self.maq.estado in ACTIVOS:
            return False, 'Ya hay una exploración en curso (%s)' % self.maq.estado
        if self._pose is None:
            self._pedir_tf(10.0)
            return False, 'Sin pose: no hay TF %s -> %s' % (self.frame_mapa, self.frame_base)
        if not self._tiene_mapa:
            return False, 'Sin mapa en /map'
        if not self._nav2_activo:
            self._consultar_nav2_activo()
            return False, 'Nav2 aún no está activo (reintenta en unos segundos)'
        if not self.cliente.server_is_ready():
            self.maq.iniciar(self._pose, t)
            self.maq.fallar('servidor navigate_to_pose no disponible', t)
            self._publicar_estado()
            return False, 'Servidor de acción navigate_to_pose no disponible'
        self.maq.iniciar(self._pose, t)
        self.get_logger().info('Exploración iniciada desde (%.2f, %.2f)' % self._pose[:2])
        self._publicar_estado()
        return True, 'Exploración iniciada'

    def _srv_iniciar(self, _req, res):
        if self.maq.estado in ACTIVOS:
            res.success, res.message = False, 'Ya hay una exploración en curso (%s)' % self.maq.estado
            return res
        if not self._tiene_mapa:
            res.success, res.message = False, 'Sin mapa en /map'
            return res
        if not self._nav2_activo:
            self._consultar_nav2_activo()
            res.success, res.message = False, 'Nav2 aún no está activo (reintenta en unos segundos)'
            return res
        # La casa se fija con la pose exacta de TF (la de /pose puede ir ~0,15 m atrasada).
        self._iniciar_pendiente = True
        self._pedir_tf(10.0)
        res.success, res.message = True, 'Iniciando: esperando la pose exacta (TF)'
        return res

    def _srv_cancelar(self, _req, res):
        if self.maq.estado not in ACTIVOS:
            res.success, res.message = False, 'No hay exploración activa (%s)' % self.maq.estado
        else:
            self._ejecutar(self.maq.cancelar(self._ahora()), motivo_cancelacion='usuario')
            res.success, res.message = True, 'Exploración cancelada'
        self._publicar_estado()
        return res

    def _srv_volver(self, _req, res):
        if self.maq.estado not in ACTIVOS:
            res.success, res.message = False, 'No hay exploración activa (%s)' % self.maq.estado
        else:
            self._ejecutar(self.maq.volver(self._ahora()))
            res.success, res.message = True, 'Volviendo al punto de salida'
        self._publicar_estado()
        return res

    # ------------------------------------------------------------------ Nav2
    def _motivo_cancelacion_tick(self, t):
        # Mismas condiciones que _tick_volviendo; solo etiqueta si se cancela.
        m = self.maq
        if m.estado == VOLVIENDO and not m.casa_pendiente:
            if t - m.t_meta > m.p.timeout_meta_s * 2:
                return 'timeout_meta'
            if t - m.ref_t > m.p.sin_progreso_s:
                return 'sin_progreso'
        return 'desconocido'

    def _ejecutar(self, acciones, motivo_cancelacion='desconocido'):
        for a in acciones:
            if a[0] == 'cancelar_meta':
                self._cancelar_meta_activa(motivo_cancelacion)
            elif a[0] == 'enviar_meta':
                self._enviar_meta(a[1])
        if acciones:
            self._publicar_estado()

    def _enviar_meta(self, meta):
        # Si había una meta viva (p. ej. cancelar+enviar casa) se invalida primero
        self._cancelar_meta_activa()
        self._gen += 1
        gen = self._gen
        goal = NavigateToPose.Goal()
        ps = PoseStamped()
        ps.header.frame_id = self.frame_mapa
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose.position.x = float(meta.x)
        ps.pose.position.y = float(meta.y)
        ps.pose.orientation.z = math.sin(meta.yaw / 2.0)
        ps.pose.orientation.w = math.cos(meta.yaw / 2.0)
        goal.pose = ps
        self._goal = {'gen': gen, 'handle': None, 'cancelar': False,
                      'regreso': self.maq.estado == VOLVIENDO}
        self.get_logger().info('Meta %d -> (%.2f, %.2f, yaw %.2f)' % (gen, meta.x, meta.y, meta.yaw))
        try:
            fut = self.cliente.send_goal_async(goal)
        except Exception:
            self._registrar_regreso(gen, 'excepcion_envio')
            raise
        fut.add_done_callback(lambda f, g=gen: self._on_goal_response(f, g))

    def _registrar_regreso(self, gen, evento, status=None, codigo=None, mensaje=None):
        if gen != self._gen or not self._goal or not self._goal.get('regreso'):
            return
        categoria = 'ausente' if mensaje is None else 'vacio' if mensaje == '' else 'sin_clasificar'
        if isinstance(mensaje, str) and mensaje:
            m = mensaje.lower()
            for clave, nombre in (('controller patience', 'paciencia_controlador'),
                                  ('failed to create plan', 'fallo_plan'),
                                  ('collision', 'colision')):
                if clave in m:
                    categoria = nombre
                    break
        status = status if type(status) is int else None
        codigo = codigo if type(codigo) is int else None
        self.get_logger().info('Regreso %d evento=%s status=%s codigo=%s mensaje=%s' %
                               (gen, evento, status, codigo, categoria))

    def _on_goal_response(self, fut, gen):
        if gen != self._gen or self._goal is None:
            # Meta obsoleta: si fue aceptada, cancélala para que Nav2 no siga con ella
            try:
                h = fut.result()
                if h is not None and h.accepted:
                    h.cancel_goal_async()
            except Exception:
                pass
            return
        try:
            handle = fut.result()
        except Exception:
            self._registrar_regreso(gen, 'excepcion_envio')
            self.get_logger().error('Fallo enviando meta')
            self._resultado(False, gen)
            return
        if handle is None or not handle.accepted:
            self._registrar_regreso(gen, 'sin_handle' if handle is None else 'rechazada')
            self.get_logger().warn('Meta %d rechazada por Nav2' % gen)
            self._nav2_activo = False         # se vuelve a preguntar en el próximo tick
            self._resultado(False, gen)
            return
        self._goal['handle'] = handle
        if self._goal['cancelar']:
            handle.cancel_goal_async()
            return
        handle.get_result_async().add_done_callback(lambda f, g=gen: self._on_resultado(f, g))

    def _on_resultado(self, fut, gen):
        if gen != self._gen:
            return                       # meta cancelada/sustituida: su resultado no cuenta
        try:
            respuesta = fut.result()
            status = respuesta.status
            resultado = getattr(respuesta, 'result', None)
            self._registrar_regreso(gen, 'resultado', status,
                                    getattr(resultado, 'error_code', None),
                                    getattr(resultado, 'error_msg', None))
        except Exception:
            self._registrar_regreso(gen, 'excepcion_resultado')
            self.get_logger().error('Fallo leyendo resultado')
            status = GoalStatus.STATUS_UNKNOWN
        self._resultado(status == GoalStatus.STATUS_SUCCEEDED, gen)

    def _resultado(self, ok, gen):
        if gen != self._gen:
            return
        self._goal = None
        self.get_logger().info('Meta %d: %s' % (gen, 'OK' if ok else 'fallida'))
        self._ejecutar(self.maq.resultado_meta(ok, self._ahora()))
        self._publicar_estado()

    def _registrar_cancelacion_regreso(self, g, motivo):
        if g and g.get('regreso'):
            self.get_logger().info('Regreso %d evento=cancelacion status=None codigo=None mensaje=%s' %
                                   (g['gen'], motivo))

    def _cancelar_meta_activa(self, motivo='desconocido'):
        g = self._goal
        if g is None:
            return
        self._registrar_cancelacion_regreso(g, motivo)
        self._gen += 1                   # invalida callbacks pendientes de esa meta
        self._goal = None
        if g['handle'] is not None:
            try:
                g['handle'].cancel_goal_async()
            except Exception as e:
                self.get_logger().warn('Cancelar meta: %s' % e)
        else:
            # Aún sin respuesta del servidor: _on_goal_response la cancelará (gen obsoleta)
            g['cancelar'] = True

    # ------------------------------------------------------------------ cierre
    def apagar(self):
        """Cancela la meta activa (si la hay) antes de salir."""
        try:
            if self.maq.estado in ACTIVOS:
                self.maq.cancelar(self._ahora())
            g = self._goal
            fut = None
            self._registrar_cancelacion_regreso(g, 'apagado')
            if g is not None and g['handle'] is not None:
                fut = g['handle'].cancel_goal_async()
            self._gen += 1
            self._goal = None
            if fut is not None:
                rclpy.spin_until_future_complete(self, fut, timeout_sec=1.5)
            self._publicar_estado()
        except Exception as e:
            self.get_logger().warn('Apagado: %s' % e)


def main(args=None):
    # Sin el manejador de señales de rclpy: así Ctrl-C/SIGTERM llegan como
    # KeyboardInterrupt y el contexto sigue vivo para cancelar la meta antes de salir.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    # Explícito también para SIGINT: un proceso lanzado en segundo plano por un shell no
    # interactivo hereda SIGINT ignorado, y entonces Python no pone su manejador.
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    nodo = Explorador()
    try:
        rclpy.spin(nodo)
    except KeyboardInterrupt:
        pass
    finally:
        nodo.apagar()
        nodo.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
