#!/usr/bin/env python3
"""Calibración de la base 2WD con el LIDAR como verdad de campo (G2).

Secuencia (todas las maniobras con el robot parado entre medias):
    escaneo estático -> avance 0,5 m (a 0,10 m/s, medido por odometría) -> escaneo ->
    retroceso 0,5 m -> escaneo -> giro 360° a izquierdas (0,6 rad/s) -> escaneo ->
    giro 360° a derechas -> escaneo
Cada par de escaneos se compara con ICP (calibracion_logica.py) y se contrasta con lo
que decían la odometría de ruedas, la fusionada y el IMU. Solo RECOMIENDA parámetros.

MODO REAL BLOQUEADO: solo funciona con --sim (contra sim_diferencial, dominio de
ensayos distinto de 0). Sin --sim sale con código 3.

Códigos de salida: 0 válido, 1 informe no válido («repetir»), 2 abortado (precondición,
seguridad o error), 3 modo real bloqueado, 4 configuración (p. ej. ROS_DOMAIN_ID=0).

Ejemplo (simulador en otro terminal, mismo dominio):
    python3 calibrar_base.py --sim --odom-ruedas /odom --odom-fusion '' \
        --laser-yaw 1.5708 --salida /tmp/informe.json
"""
import argparse
import json
import math
import os
import signal
import sys
import time
import traceback
import types

MENSAJE_MODO_REAL = ('Modo real pendiente: 2WD montado, cadena a motores (B2) y Víctor '
                     'presente')

# Estos módulos se importan al empezar a ejecutar (no hacen falta para el modo bloqueado).
np = rclpy = cl = None
Imu = LaserScan = Odometry = PoseStamped = TwistStamped = None


class Abortado(Exception):
    """Fin anticipado y controlado: el robot se para y se informa del motivo."""

    def __init__(self, motivo, codigo=2):
        super().__init__(motivo)
        self.motivo = motivo
        self.codigo = codigo


def _args(argv=None):
    p = argparse.ArgumentParser(description='Calibración de la base 2WD con el LIDAR (solo --sim)')
    p.add_argument('--sim', action='store_true',
                   help='contra el simulador (único modo permitido por ahora)')
    p.add_argument('--salida', default='', help='ruta del informe JSON')
    p.add_argument('--cmd-topic', default='/cmd_vel', help='TwistStamped de consignas')
    p.add_argument('--scan-topic', default='/scan')
    p.add_argument('--odom-ruedas', default='/odom_raw', help="'' para omitir")
    p.add_argument('--odom-fusion', default='/odom', help="'' para omitir")
    p.add_argument('--imu', default='/imu/data_raw', help="'' para omitir")
    p.add_argument('--verdad', default='/sim/verdad',
                   help="pose verdadera del simulador (solo informativa); '' para omitir")
    p.add_argument('--laser-x', type=float, default=0.0, help='LIDAR en el marco de la base (m)')
    p.add_argument('--laser-y', type=float, default=0.0)
    p.add_argument('--laser-yaw', type=float, default=0.0, help='giro del LIDAR (rad)')
    p.add_argument('--avance', type=float, default=0.5, help='m')
    p.add_argument('--v-lin', type=float, default=0.10, help='m/s')
    p.add_argument('--w-giro', type=float, default=0.6, help='rad/s')
    # Valores actuales (solo para calcular las recomendaciones; por defecto los de
    # src/rrc_lite_ros2/config/rrc_lite_params.yaml).
    p.add_argument('--rps-calib', type=float, default=4.10)
    p.add_argument('--track-width', type=float, default=0.140)
    p.add_argument('--gyro-scale', type=float, default=1.000)
    return p.parse_args(argv)


def _importar():
    global np, rclpy, cl, Imu, LaserScan, Odometry, PoseStamped, TwistStamped
    import numpy as _np
    import rclpy as _rclpy
    import rclpy.signals  # noqa: F401
    from geometry_msgs.msg import PoseStamped as _P, TwistStamped as _T
    from nav_msgs.msg import Odometry as _O
    from sensor_msgs.msg import Imu as _I, LaserScan as _L
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    import calibracion_logica as _cl
    np, rclpy, cl = _np, _rclpy, _cl
    Imu, LaserScan, Odometry, PoseStamped, TwistStamped = _I, _L, _O, _P, _T


def _yaw(q):
    return 2.0 * math.atan2(q.z, q.w)


class SeguidorOdom:
    """Pose y ángulo acumulado (sin saltos de ±π) de una fuente de odometría."""

    def __init__(self):
        self.recibido = False
        self.activo = False
        self.t = 0.0                # llegada (monotonic)
        self.x = self.y = self.yaw = 0.0
        self.acum = 0.0

    def actualizar(self, msg):
        yaw = _yaw(msg.pose.pose.orientation)
        if self.recibido:
            self.acum += cl.envolver(yaw - self.yaw)
        self.x, self.y, self.yaw = msg.pose.pose.position.x, msg.pose.pose.position.y, yaw
        self.recibido = True
        self.t = time.monotonic()

    def instantanea(self):
        return {'x': self.x, 'y': self.y, 'yaw': self.yaw, 'acum': self.acum}


class IntegradorImu:
    """∫ωz dt (trapecio con el sello del mensaje) y suma de muestras para estimar el sesgo."""

    def __init__(self):
        self.recibido = False
        self.t = 0.0
        self.integral = 0.0
        self._w = None
        self._ts = None
        self.tiempo = 0.0           # tiempo integrado (s), para restar el sesgo
        self.ventana = None         # lista de ωz mientras se estima el sesgo

    def actualizar(self, msg):
        w = msg.angular_velocity.z
        ts = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if ts == 0.0:
            ts = time.monotonic()
        if self._ts is not None:
            dt = ts - self._ts
            if 0.0 < dt < 0.5:
                self.integral += 0.5 * (w + self._w) * dt
                self.tiempo += dt
        self._w, self._ts = w, ts
        self.recibido = True
        self.t = time.monotonic()
        if self.ventana is not None:
            self.ventana.append(w)

    def instantanea(self):
        return {'integral': self.integral, 'tiempo': self.tiempo}


class Calibrador:
    HZ_CMD = 25.0

    def __init__(self, args):
        self.a = args
        self.laser = (args.laser_x, args.laser_y, args.laser_yaw)
        self.nodo = rclpy.create_node('calibrar_base')
        from rclpy.qos import qos_profile_sensor_data as qos
        self.pub = self.nodo.create_publisher(TwistStamped, args.cmd_topic, 10)
        self.odom = {}
        self.imu = None
        self.verdad = None            # SeguidorOdom (pose verdadera, solo simulación)
        if args.odom_ruedas:
            self.odom['odom_ruedas'] = SeguidorOdom()
            self.nodo.create_subscription(
                Odometry, args.odom_ruedas, lambda m: self.odom['odom_ruedas'].actualizar(m), qos)
        if args.odom_fusion:
            self.odom['odom_fusion'] = SeguidorOdom()
            self.nodo.create_subscription(
                Odometry, args.odom_fusion, lambda m: self.odom['odom_fusion'].actualizar(m), qos)
        if args.imu:
            self.imu = IntegradorImu()
            self.nodo.create_subscription(Imu, args.imu, self._on_imu, qos)
        if args.verdad:
            self.verdad = SeguidorOdom()
            self.nodo.create_subscription(PoseStamped, args.verdad, self._on_verdad, qos)
        self.nodo.create_subscription(LaserScan, args.scan_topic, self._on_scan, qos)
        self.scan = None              # último (rangos, ángulos, range_min, range_max)
        self.t_scan = 0.0
        self.captura = None           # lista de rangos mientras se promedia
        self.interrumpido = False
        self.t_ultimo_cmd = 0.0
        self.informe = {'version': 1, 'modo': 'sim', 'maniobras': {}, 'escaneos': {}}

    # -- callbacks -----------------------------------------------------------
    def _on_imu(self, msg):
        if self.imu is not None:
            self.imu.actualizar(msg)

    def _on_verdad(self, msg):
        if self.verdad is None:
            return
        # Adapta PoseStamped al interfaz de SeguidorOdom.actualizar (msg.pose.pose).
        self.verdad.actualizar(types.SimpleNamespace(pose=msg))

    def _on_scan(self, msg):
        r = np.asarray(msg.ranges, dtype=float)
        ang = cl.angulos_scan(msg.angle_min, msg.angle_increment, len(r))
        self.scan = (r, ang, float(msg.range_min), float(msg.range_max))
        self.t_scan = time.monotonic()
        if self.captura is not None:
            self.captura.append(r)

    # -- utilidades de bajo nivel ---------------------------------------------
    def instalar_senales(self):
        def manejador(signum, _frame):
            self.interrumpido = True
        signal.signal(signal.SIGINT, manejador)
        signal.signal(signal.SIGTERM, manejador)

    def publicar(self, v, w):
        msg = TwistStamped()
        msg.header.stamp = self.nodo.get_clock().now().to_msg()
        msg.header.frame_id = 'base_footprint'
        msg.twist.linear.x = float(v)
        msg.twist.angular.z = float(w)
        self.pub.publish(msg)
        self.t_ultimo_cmd = time.monotonic()

    def parar(self, segundos=1.0):
        """Velocidad cero durante `segundos` (sin depender de spin ni de excepciones)."""
        fin = time.monotonic() + segundos
        while True:
            try:
                self.publicar(0.0, 0.0)
            except Exception:  # noqa: BLE001  (último recurso: seguir intentándolo)
                pass
            if time.monotonic() >= fin:
                break
            time.sleep(1.0 / self.HZ_CMD)

    def vigilar(self, v, w, vigilar_obstaculos=True):
        """Comprobaciones de seguridad comunes a toda fase activa."""
        if self.interrumpido:
            raise Abortado('interrumpido por el usuario (Ctrl+C / señal)')
        ahora = time.monotonic()
        if ahora - self.t_scan > 0.5:
            raise Abortado('el escaneo lleva %.1f s sin llegar' % (ahora - self.t_scan))
        for nombre, o in self.odom.items():
            if o.activo and ahora - o.t > 0.5:
                raise Abortado('la odometría %s lleva %.1f s sin llegar' % (nombre, ahora - o.t))
        if not vigilar_obstaculos or self.scan is None:
            return
        r, ang, rmin, rmax = self.scan
        if abs(v) > 1e-6:
            centro = 0.0 if v > 0 else math.pi
            if cl.hay_obstaculo_cerca(r, ang, cl.PARADA_FRENTE, self.laser, centro,
                                      range_min=max(rmin, 0.05), range_max=rmax):
                raise Abortado('obstáculo a menos de %.2f m %s durante el %s'
                               % (cl.PARADA_FRENTE, 'delante' if v > 0 else 'detrás',
                                  'avance' if v > 0 else 'retroceso'))
        elif abs(w) > 1e-6:
            if cl.hay_obstaculo_cerca(r, ang, 0.20, self.laser, 0.0, semiancho=math.pi,
                                      range_min=max(rmin, 0.05), range_max=rmax):
                raise Abortado('obstáculo a menos de 0,20 m durante el giro')

    def paso(self, v, w, vigilar_obstaculos=True):
        """Una iteración: spin, vigilancia y (a ~25 Hz) reenvío de la consigna."""
        rclpy.spin_once(self.nodo, timeout_sec=0.02)
        self.vigilar(v, w, vigilar_obstaculos)
        if time.monotonic() - self.t_ultimo_cmd >= 1.0 / self.HZ_CMD:
            self.publicar(v, w)

    def esperar(self, segundos, v=0.0, w=0.0):
        fin = time.monotonic() + segundos
        while time.monotonic() < fin:
            self.paso(v, w, vigilar_obstaculos=False)

    # -- fases ------------------------------------------------------------------
    def esperar_datos(self, timeout=8.0):
        """Espera el primer escaneo y la primera odometría; fija las fuentes activas."""
        fin = time.monotonic() + timeout
        for o in self.odom.values():
            o.activo = False
        while time.monotonic() < fin:
            rclpy.spin_once(self.nodo, timeout_sec=0.05)
            if self.interrumpido:
                raise Abortado('interrumpido por el usuario')
            todas = (self.scan is not None and all(o.recibido for o in self.odom.values())
                     and (self.imu is None or self.imu.recibido)
                     and (self.verdad is None or self.verdad.recibido))
            minimo = self.scan is not None and any(o.recibido for o in self.odom.values())
            transcurrido = time.monotonic() - (fin - timeout)
            # Sale en cuanto llega todo lo configurado; si falta algo, espera hasta 4 s
            # (las fuentes que no lleguen se omiten sin error).
            if todas or (minimo and transcurrido > 4.0):
                break
        if self.scan is None:
            raise Abortado('no llega ningún escaneo en %s' % self.a.scan_topic)
        activas = [n for n, o in self.odom.items() if o.recibido]
        if not activas:
            raise Abortado('no llega ninguna odometría (%s / %s)'
                           % (self.a.odom_ruedas or '-', self.a.odom_fusion or '-'))
        for n, o in self.odom.items():
            o.activo = o.recibido
        if self.imu is not None and not self.imu.recibido:
            self.imu = None             # sin IMU: se omite sin error
        if self.verdad is not None and not self.verdad.recibido:
            self.verdad = None
        self.informe['fuentes'] = {'odometria': activas, 'imu': self.imu is not None,
                                   'verdad_sim': self.verdad is not None,
                                   'omitidas': [n for n in self.odom if n not in activas]}
        self.principal = 'odom_ruedas' if 'odom_ruedas' in activas else 'odom_fusion'

    def instantanea(self):
        s = {n: o.instantanea() for n, o in self.odom.items() if o.activo}
        if self.imu is not None:
            s['imu'] = self.imu.instantanea()
        if self.verdad is not None:
            s['verdad'] = self.verdad.instantanea()
        return s

    def escaneo_estatico(self, nombre, estimar_sesgo_imu=False):
        """1 s de asentamiento + ~2 s de promedio con el robot parado."""
        self.esperar(1.0)
        snap = self.instantanea()           # el robot ya está quieto
        self.captura = []
        if estimar_sesgo_imu and self.imu is not None:
            self.imu.ventana = []
        self.esperar(2.0)
        lista, self.captura = self.captura, None
        if len(lista) < 5:
            raise Abortado('solo %d escaneos en la ventana de 2 s (mínimo 5)' % len(lista))
        _, ang, rmin, rmax = self.scan
        rangos = cl.promediar_escaneos(lista, max(rmin, 0.05), rmax)
        if estimar_sesgo_imu and self.imu is not None and self.imu.ventana:
            self.sesgo_imu = float(np.mean(self.imu.ventana))
            self.imu.ventana = None
        pts = cl.scan_a_puntos(rangos, ang, max(rmin, 0.05), rmax)
        self.informe['escaneos'][nombre] = {'n_escaneos': len(lista), 'rayos': int(len(rangos)),
                                            'puntos': int(len(pts))}
        return {'rangos': rangos, 'angulos': ang, 'puntos': pts, 'snap': snap,
                'rmin': max(rmin, 0.05), 'rmax': rmax}

    def moverse(self, nombre, v, w, listo, duracion_prevista):
        """Ejecuta una maniobra hasta que listo() sea cierto; aborta al doble de lo previsto."""
        t0 = time.monotonic()
        limite = 2.0 * duracion_prevista
        while True:
            self.paso(v, w)
            if listo():
                break
            if time.monotonic() - t0 > limite:
                raise Abortado('la maniobra «%s» supera el doble de lo previsto (%.1f s)'
                               % (nombre, limite))
        self.informe['maniobras'].setdefault(nombre, {})['duracion_s'] = round(
            time.monotonic() - t0, 2)
        self.parar_suave()

    def parar_suave(self):
        """Cero explícito inmediato; el asentamiento lo hace el siguiente escaneo."""
        for _ in range(3):
            self.publicar(0.0, 0.0)
            time.sleep(0.02)

    def avance(self, nombre, signo, snap0, objetivo):
        o = self.odom[self.principal]
        x0, y0 = o.x, o.y
        self.moverse(nombre, signo * self.a.v_lin, 0.0,
                     lambda: math.hypot(o.x - x0, o.y - y0) >= objetivo,
                     objetivo / self.a.v_lin)

    def giro(self, nombre, signo):
        o = self.odom[self.principal]
        a0 = o.acum
        self.moverse(nombre, 0.0, signo * self.a.w_giro,
                     lambda: abs(o.acum - a0) >= 2.0 * math.pi,
                     2.0 * math.pi / self.a.w_giro)

    # -- análisis ----------------------------------------------------------------
    def analizar_par(self, nombre, ini, fin, tipo, signo):
        """ICP entre dos escaneos + incrementos de cada fuente en esa maniobra."""
        p0, p1 = ini['snap'], fin['snap']
        # Estimación inicial de la base con la odometría principal (marco de la base inicial).
        pr = self.principal
        a = (p0[pr]['x'], p0[pr]['y'], p0[pr]['yaw'])
        b = (p1[pr]['x'], p1[pr]['y'], p1[pr]['yaw'])
        est_base = cl.componer(cl.inversa(a), b)
        est_laser = cl.movimiento_laser(est_base, self.laser)
        res = cl.icp_multiinicio(fin['puntos'], ini['puntos'], inicial=est_laser)
        base = cl.movimiento_base((res['dx'], res['dy'], res['dth']), self.laser)
        valido, motivos = cl.validar_icp(res)
        m = {'tipo': tipo, 'icp': {k: (round(v, 5) if isinstance(v, float) else v)
                                   for k, v in res.items()},
             'icp_valido': valido, 'icp_motivos': motivos,
             'base_dx': base[0], 'base_dy': base[1], 'base_dth': base[2], 'fuentes': {}}
        if tipo == 'lineal':
            d_true = math.hypot(base[0], base[1])
            m['dist_verdadera'] = d_true
            m['deriva_lateral_m_por_m'] = cl.deriva_lateral_por_metro(base[1], d_true)
            for n in p0:
                if n in ('imu', 'verdad'):
                    continue
                d_src = math.hypot(p1[n]['x'] - p0[n]['x'], p1[n]['y'] - p0[n]['y'])
                m['fuentes'][n] = {'dist': d_src, 'k_lin': cl.factor_lineal(d_true, d_src)}
        else:
            nom = {n: p1[n]['acum'] - p0[n]['acum'] for n in p0 if n in self.odom}
            if self.imu is not None and 'imu' in p0:
                dt = p1['imu']['tiempo'] - p0['imu']['tiempo']
                nom['imu'] = (p1['imu']['integral'] - p0['imu']['integral']
                              - getattr(self, 'sesgo_imu', 0.0) * dt)
            ref = nom.get(pr)
            ang_true = cl.resolver_giro_completo(base[2], ref, signo)
            m['ang_verdadero'] = ang_true
            m['desplazamiento_durante_giro_m'] = math.hypot(base[0], base[1])
            for n, ang in nom.items():
                m['fuentes'][n] = {'ang': ang, 'k_ang': cl.factor_angular(ang_true, ang)}
        if 'verdad' in p0:
            v0, v1 = p0['verdad'], p1['verdad']
            if tipo == 'lineal':
                m['verdad_sim'] = {'dist': math.hypot(v1['x'] - v0['x'], v1['y'] - v0['y'])}
            else:
                m['verdad_sim'] = {'ang': v1['acum'] - v0['acum']}
        self.informe['maniobras'].setdefault(nombre, {}).update(m)
        return m

    def consolidar(self, ms):
        """Factores medios por fuente, coherencia ida/vuelta, validez y recomendaciones."""
        inf = self.informe
        fuentes = {}
        motivos = []
        for nombre, m in ms.items():
            if not m['icp_valido']:
                motivos.append('ICP «%s» no válido: %s' % (nombre, '; '.join(m['icp_motivos'])))
        pares = (('k_lin', 'avance', 'retroceso'), ('k_ang', 'giro_izq', 'giro_der'))
        nombres = set()
        for m in ms.values():
            nombres.update(m['fuentes'])
        for n in sorted(nombres):
            f = {}
            for clave, ida, vuelta in pares:
                k1 = ms[ida]['fuentes'].get(n, {}).get(clave)
                k2 = ms[vuelta]['fuentes'].get(n, {}).get(clave)
                if k1 is None and k2 is None:
                    continue
                media, coh, dif = cl.media_ida_vuelta(k1, k2)
                f[clave] = {'ida': k1, 'vuelta': k2, 'media': media, 'coherente': coh,
                            'diferencia_relativa': dif}
                if not coh:
                    motivos.append('%s %s: ida/vuelta incoherentes (%s)' % (
                        n, clave, 'sin dato' if dif is None else '%.1f %%' % (100 * dif)))
                elif not 0.5 <= media <= 2.0:
                    motivos.append('%s %s = %.3f fuera de [0,5; 2,0]' % (n, clave, media))
            if f:
                fuentes[n] = f
        inf['factores'] = fuentes
        inf['deriva_lateral_m_por_m'] = {
            'avance': ms['avance'].get('deriva_lateral_m_por_m'),
            'retroceso': ms['retroceso'].get('deriva_lateral_m_por_m')}
        inf['sesgo_imu_rad_s'] = getattr(self, 'sesgo_imu', None)

        def media_de(fuente, clave):
            d = fuentes.get(fuente, {}).get(clave)
            return d['media'] if d and d['coherente'] else None

        inf['parametros_actuales'] = {'rps_calib': self.a.rps_calib,
                                      'track_width': self.a.track_width,
                                      'gyro_scale': self.a.gyro_scale,
                                      'nota': 'valores asumidos (CLI), no leídos del robot'}
        rec = cl.recomendar(media_de('odom_ruedas', 'k_lin'), media_de('odom_ruedas', 'k_ang'),
                            media_de('imu', 'k_ang'), self.a.rps_calib, self.a.track_width,
                            self.a.gyro_scale)
        inf['recomendaciones'] = {
            k: v for k, v in rec.items()}
        inf['recomendaciones']['nota'] = ('Solo recomendaciones: nada se escribe. rps_calib y '
                                          'track_width deben aplicarse JUNTOS.')
        if 'odom_ruedas' not in fuentes:
            motivos.append('sin odometría de ruedas: no se pueden recomendar rps_calib ni '
                           'track_width')
        inf['motivos_no_valido'] = motivos
        inf['valido'] = not motivos
        inf['accion'] = 'aplicar recomendaciones' if inf['valido'] else 'repetir'

    # -- orquesta ------------------------------------------------------------------
    def ejecutar(self):
        a = self.a
        self.esperar_datos()
        s0 = self.escaneo_estatico('s0', estimar_sesgo_imu=True)
        ok, msgs, datos = cl.comprobar_precondiciones(
            s0['rangos'], s0['angulos'], self.laser, a.avance, range_min=s0['rmin'],
            range_max=s0['rmax'])
        self.informe['precondiciones'] = {'ok': ok, 'mensajes': msgs, 'datos': datos}
        if not ok:
            raise Abortado('precondiciones no cumplidas (el robot NO se ha movido): '
                           + ' | '.join(msgs))
        self.avance('avance', +1, s0['snap'], a.avance)
        s1 = self.escaneo_estatico('s1')
        self.avance('retroceso', -1, s1['snap'], a.avance)
        s2 = self.escaneo_estatico('s2')
        self.giro('giro_izq', +1)
        s3 = self.escaneo_estatico('s3')
        self.giro('giro_der', -1)
        s4 = self.escaneo_estatico('s4')
        ms = {
            'avance': self.analizar_par('avance', s0, s1, 'lineal', +1),
            'retroceso': self.analizar_par('retroceso', s1, s2, 'lineal', -1),
            'giro_izq': self.analizar_par('giro_izq', s2, s3, 'giro', +1),
            'giro_der': self.analizar_par('giro_der', s3, s4, 'giro', -1),
        }
        self.consolidar(ms)
        # Cierre: el robot debe haber vuelto al sitio (comprobación de coherencia global).
        cierre = cl.icp_multiinicio(s4['puntos'], s0['puntos'], inicial=(0.0, 0.0, 0.0))
        self.informe['cierre_s0_s4'] = {k: (round(v, 5) if isinstance(v, float) else v)
                                        for k, v in cierre.items()}


def resumen(inf):
    """Texto legible del informe."""
    L = ['', '=== Calibración de la base (simulación) ===']
    estado = inf.get('estado')
    if estado != 'completado':
        L.append('ESTADO: %s' % estado)
        L.append('Motivo: %s' % inf.get('motivo', '-'))
        return '\n'.join(L)

    def f(x, n=4):
        return '-' if x is None else ('%.*f' % (n, x))
    for n, fs in inf['factores'].items():
        for clave, d in fs.items():
            L.append('%-12s %-6s ida %s  vuelta %s  media %s  %s' % (
                n, clave, f(d['ida']), f(d['vuelta']), f(d['media']),
                'coherente' if d['coherente'] else 'INCOHERENTE'))
    dl = inf['deriva_lateral_m_por_m']
    L.append('Deriva lateral (m por m): avance %s, retroceso %s' % (f(dl['avance'], 3),
                                                                    f(dl['retroceso'], 3)))
    for n, m in inf['maniobras'].items():
        if 'icp' in m:
            L.append('ICP %-9s rmse %.4f m  inliers %.0f %%  %s' % (
                n, m['icp']['rmse'], 100 * m['icp']['inliers'],
                'ok' if m['icp_valido'] else 'NO VÁLIDO'))
    r = inf['recomendaciones']
    L.append('Recomendaciones (solo recomendar): rps_calib %s -> %s | track_width %s -> %s | '
             'gyro_scale %s -> %s' % (
                 f(inf['parametros_actuales']['rps_calib'], 3), f(r['rps_calib'], 3),
                 f(inf['parametros_actuales']['track_width'], 4), f(r['track_width'], 4),
                 f(inf['parametros_actuales']['gyro_scale'], 4), f(r['gyro_scale'], 4)))
    L.append('VÁLIDO: %s -> %s' % ('sí' if inf['valido'] else 'NO', inf['accion']))
    for mt in inf['motivos_no_valido']:
        L.append('  - ' + mt)
    return '\n'.join(L)


def main(argv=None):
    args = _args(argv)
    if not args.sim:
        print(MENSAJE_MODO_REAL, file=sys.stderr)
        return 3
    dominio = os.environ.get('ROS_DOMAIN_ID', '')
    if dominio in ('', '0'):
        print('calibrar_base: en --sim hace falta ROS_DOMAIN_ID distinto de 0 (el 0 es el robot '
              'real); ROS_DOMAIN_ID=%r' % dominio, file=sys.stderr)
        return 4
    try:
        _importar()
    except ImportError as e:
        print('calibrar_base: faltan dependencias (numpy/rclpy): %s' % e, file=sys.stderr)
        return 4
    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    cal = None
    codigo = 0
    t0 = time.monotonic()
    try:
        cal = Calibrador(args)
        cal.instalar_senales()
        try:
            cal.ejecutar()
            cal.informe['estado'] = 'completado'
            codigo = 0 if cal.informe['valido'] else 1
        except Abortado as e:
            cal.informe['estado'] = 'abortado'
            cal.informe['motivo'] = e.motivo
            codigo = e.codigo
        except Exception as e:  # noqa: BLE001
            cal.informe['estado'] = 'error'
            cal.informe['motivo'] = '%s: %s' % (type(e).__name__, e)
            cal.informe['traza'] = traceback.format_exc()
            codigo = 2
        finally:
            cal.parar(1.0)        # SIEMPRE: velocidad cero durante 1 s
    finally:
        if cal is not None:
            cal.informe['duracion_total_s'] = round(time.monotonic() - t0, 1)
            if args.salida:
                with open(args.salida, 'w', encoding='utf-8', newline='\n') as fh:
                    json.dump(cal.informe, fh, indent=2, ensure_ascii=False, default=float)
            print(resumen(cal.informe))
            cal.nodo.destroy_node()
        rclpy.try_shutdown()
    return codigo


if __name__ == '__main__':
    sys.exit(main())
