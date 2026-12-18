#!/usr/bin/env python3
"""Lógica pura (numpy, sin ROS) de la calibración de la base 2WD con el LIDAR (G2).

El LIDAR actúa de «verdad de campo»: se comparan dos escaneos estáticos (antes y
después de cada maniobra) con ICP 2D y se contrasta el movimiento medido con el que
decía la odometría o el giroscopio. De ahí salen factores y RECOMENDACIONES de
parámetros. Este módulo nunca escribe parámetros: solo calcula.

Convenios
---------
* Pose SE(2) = (x, y, th). ``componer(a, b)`` = a ∘ b (primero b, luego a).
* ICP: ``icp_2d(B, A)`` devuelve P tal que  A ≈ P ∘ B, es decir, la pose del sensor
  en el segundo escaneo expresada en el marco del sensor del primero.
* El LIDAR puede ir girado/desplazado respecto a la base: ``laser = (lx, ly, lyaw)`` es
  la pose del marco del LIDAR en el marco de la base. El movimiento de la base es
  L ∘ P ∘ L⁻¹ (``movimiento_base``).
* Factor = valor_verdadero / valor_medido_por_la_fuente. k_lin < 1 significa que la
  odometría cree avanzar de más.

Fórmulas de las recomendaciones (derivadas de differential_kinematics.py y
rrc_lite_node.py)
-------------------------------------------------------------------------------
La cinemática hace  v_rueda = vx ∓ wz·track/2  y manda al firmware
rps = v_rueda · rps_calib / (2π·radio). La odometría /odom_raw se integra de las
CONSIGNAS (la placa no da encoders), así que «distancia odometría» = distancia
ordenada y la distancia real es k_lin · ordenada.

1. rps_calib. Si el robot recorre k_lin · lo ordenado, para que recorra justo lo
   ordenado hay que pedir a las ruedas 1/k_lin veces más (o menos) rps:
       rps_calib_nuevo = rps_calib / k_lin
   Comprobación con la nota del 2026-07-03 (97,5 cm reales de 100 con 4,0 -> 4,10):
   k_lin = 0,975 -> 4,0 / 0,975 = 4,10.
2. track_width efectivo. Con la velocidad de rueda ya corregida (punto 1) la rueda
   recorre lo ordenado; el giro real es s_rueda / track_real, y el ordenado es
   s_rueda / track_param. Antes de corregir (1), el giro real vale
       k_ang = k_lin · track_param / track_real
   (la rueda recorre k_lin veces lo ordenado y el giro se reparte sobre track_real),
   luego
       track_width_nuevo = track_width · k_lin / k_ang
   Ambas correcciones van JUNTAS (la segunda supone la primera). Supuesto: el
   factor de rueda en giro sobre el sitio es el mismo que en línea recta; en un
   robot skid-steer sobre parquet el patinaje lo absorbe track_width, que por eso
   es un valor «efectivo» y no el geométrico.
3. gyro_scale. rrc_lite_node publica ωz = (gz − sesgo) · gyro_scale, así que el
   ángulo integrado del IMU es proporcional a gyro_scale actual:
       gyro_scale_nuevo = gyro_scale · θ_verdadero / θ_imu
   Comprobación con la nota del 2026-12-16: 1,053 · 1079,8 / 1136,9 = 1,000.
"""
import math

import numpy as np

DOS_PI = 2.0 * math.pi

# ---------------------------------------------------------------------------
# Umbrales por defecto
# ---------------------------------------------------------------------------
ICP_RMSE_MAX = 0.03          # m: rmse máximo de los inliers para fiarse del ICP
ICP_INLIERS_MIN = 0.60       # fracción mínima de puntos con correspondencia buena
COHERENCIA_MAX = 0.02        # diferencia relativa máxima ida/vuelta (2 %)
HUECO_MIN = 0.35             # m: espacio libre alrededor para poder girar
FRENTE_MIN = 0.60            # m: distancia mínima al obstáculo de delante
FRENTE_MAX = 3.00            # m: distancia máxima (LIDAR fiable y con puntos)
FRENTE_SECTOR = math.radians(15.0)
FRENTE_PUNTOS_MIN = 5
PARADA_FRENTE = 0.30         # m: umbral de seguridad durante el avance
MARGEN_AVANCE = 1.2          # el real puede pasarse de lo odométrico: 20 % de margen


# ---------------------------------------------------------------------------
# SE(2)
# ---------------------------------------------------------------------------
def envolver(a):
    """Ángulo a (-pi, pi]."""
    a = (a + math.pi) % DOS_PI - math.pi
    return math.pi if a == -math.pi else a


def componer(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], envolver(a[2] + b[2]))


def inversa(p):
    c, s = math.cos(p[2]), math.sin(p[2])
    return (-(c * p[0] + s * p[1]), s * p[0] - c * p[1], envolver(-p[2]))


def movimiento_base(p_laser, laser=(0.0, 0.0, 0.0)):
    """Movimiento del LIDAR (marco del LIDAR del primer escaneo) -> movimiento de la base
    (marco de la base del primer escaneo): L ∘ P ∘ L⁻¹."""
    return componer(componer(laser, p_laser), inversa(laser))


def movimiento_laser(p_base, laser=(0.0, 0.0, 0.0)):
    """Inversa de movimiento_base: L⁻¹ ∘ M ∘ L (para pasar una estimación de la odometría)."""
    return componer(componer(inversa(laser), p_base), laser)


# ---------------------------------------------------------------------------
# LaserScan -> puntos
# ---------------------------------------------------------------------------
def angulos_scan(angle_min, angle_increment, n):
    return angle_min + angle_increment * np.arange(n)


def rangos_validos(rangos, range_min=0.0, range_max=float('inf')):
    """Máscara de rangos finitos y dentro de [range_min, range_max]."""
    r = np.asarray(rangos, dtype=float)
    if not math.isfinite(range_max) or range_max <= 0.0:
        range_max = float('inf')
    with np.errstate(invalid='ignore'):
        return np.isfinite(r) & (r >= max(range_min, 1e-3)) & (r <= range_max)


def scan_a_puntos(rangos, angulos, range_min=0.0, range_max=float('inf')):
    """(rangos, ángulos) -> array (N, 2) con los puntos válidos en el marco del sensor."""
    r = np.asarray(rangos, dtype=float)
    a = np.asarray(angulos, dtype=float)
    m = rangos_validos(r, range_min, range_max)
    return np.column_stack((r[m] * np.cos(a[m]), r[m] * np.sin(a[m])))


def promediar_escaneos(lista_rangos, range_min=0.0, range_max=float('inf'), fraccion_min=0.5):
    """Mediana por rayo de varios escaneos del mismo sensor (robot parado).

    Un rayo queda inf si es válido en menos de ``fraccion_min`` de los escaneos."""
    if len(lista_rangos) == 0:
        raise ValueError('no hay escaneos que promediar')
    r = np.vstack([np.asarray(x, dtype=float) for x in lista_rangos])
    ok = np.vstack([rangos_validos(x, range_min, range_max) for x in r])
    r = np.where(ok, r, np.nan)
    n_ok = ok.sum(axis=0)
    salida = np.full(r.shape[1], np.inf)
    buenos = n_ok >= max(1.0, fraccion_min * r.shape[0])
    if buenos.any():
        # nanmedian columna a columna solo donde hay datos suficientes.
        salida[buenos] = np.nanmedian(r[:, buenos], axis=0)
    return salida


# ---------------------------------------------------------------------------
# ICP 2D punto a punto robusto
# ---------------------------------------------------------------------------
def _kabsch(p, q):
    """Transformación rígida (R, t) que mejor lleva p sobre q (mínimos cuadrados)."""
    cp, cq = p.mean(axis=0), q.mean(axis=0)
    h = (p - cp).T @ (q - cq)
    u, _, vt = np.linalg.svd(h)
    d = np.sign(np.linalg.det(vt.T @ u.T)) or 1.0
    r = vt.T @ np.diag((1.0, d)) @ u.T
    return r, cq - r @ cp


def _rejilla_vecinos(pts_t, dest):
    """Vecino más cercano por fuerza bruta (N,M pequeños: <= ~720 puntos) -> (idx, dist)."""
    d2 = ((pts_t[:, None, :] - dest[None, :, :]) ** 2).sum(axis=2)
    idx = d2.argmin(axis=1)
    return idx, np.sqrt(d2[np.arange(len(pts_t)), idx])


def _submuestrear(p, maximo):
    if len(p) <= maximo:
        return p
    return p[np.linspace(0, len(p) - 1, maximo).astype(int)]


def _normales(dst, ventana=2, dist_vecino=0.20):
    """Normal local (N,2) de cada punto del destino, ajustada con sus vecinos en el orden del
    escaneo (±ventana puntos a menos de dist_vecino). Normal nula si hay menos de 3 vecinos."""
    n = len(dst)
    idx = np.clip(np.arange(n)[:, None] + np.arange(-ventana, ventana + 1)[None, :], 0, n - 1)
    vec = dst[idx]                                          # (n, 2*ventana+1, 2)
    ok = np.linalg.norm(vec - dst[:, None, :], axis=2) < dist_vecino
    cnt = ok.sum(axis=1)
    w = ok[:, :, None].astype(float)
    media = (vec * w).sum(axis=1) / np.maximum(cnt, 1)[:, None]
    c = (vec - media[:, None, :]) * w
    cov = np.einsum('nki,nkj->nij', c, c)
    _, vecs = np.linalg.eigh(cov)                           # autovalores ascendentes
    normal = vecs[:, :, 0]
    normal[cnt < 3] = 0.0
    return normal


def _seleccion(dist, dmax, recorte):
    cand = np.where(dist < dmax)[0]
    if len(cand) < 10:
        return None
    orden = cand[np.argsort(dist[cand])]
    return orden[:max(10, int(round(len(orden) * (1.0 - recorte))))]


def icp_2d(fuente, destino, inicial=(0.0, 0.0, 0.0), iteraciones=30, dist_max_ini=0.60,
           dist_max_fin=0.10, recorte=0.20, dist_inlier=0.05, max_puntos=720,
           iteraciones_linea=15):
    """ICP 2D robusto: correspondencia por vecino más cercano (fuerza bruta), distancia
    máxima decreciente y recorte del peor ``recorte`` de las parejas.

    Fase 1: punto a punto (Kabsch), ``iteraciones`` pasos. Fase 2: refinado punto a línea
    (``iteraciones_linea`` pasos) con las normales locales del destino; elimina el sesgo
    que el punto a punto sufre cuando los puntos del LIDAR de un escaneo y otro caen en
    sitios distintos de la misma pared.

    Devuelve dict: dx, dy, dth (pose del 2.º escaneo en el marco del 1.º, o sea
    destino ≈ P ∘ fuente), rmse (m, parejas conservadas, distancia punto-punto), inliers
    (fracción de puntos de la fuente con vecino a < dist_inlier), iteraciones.
    """
    src = _submuestrear(np.asarray(fuente, dtype=float), max_puntos)
    dst = _submuestrear(np.asarray(destino, dtype=float), max_puntos)
    if len(src) < 10 or len(dst) < 10:
        return {'dx': 0.0, 'dy': 0.0, 'dth': 0.0, 'rmse': float('inf'), 'inliers': 0.0,
                'iteraciones': 0, 'ok': False}
    th = float(inicial[2])
    c, s = math.cos(th), math.sin(th)
    r = np.array([[c, -s], [s, c]])
    t = np.array([inicial[0], inicial[1]], dtype=float)
    iters = 0
    for k in range(int(iteraciones)):
        iters = k + 1
        # Distancia máxima: geométrica de dist_max_ini a dist_max_fin.
        f = k / max(1, iteraciones - 1)
        dmax = dist_max_ini * (dist_max_fin / dist_max_ini) ** f
        idx, dist = _rejilla_vecinos(src @ r.T + t, dst)
        conservar = _seleccion(dist, dmax, recorte)
        if conservar is None:
            break
        r2, t2 = _kabsch(src[conservar], dst[idx[conservar]])
        d_t = float(np.hypot(*(t2 - t)))
        d_r = abs(math.atan2(r2[1, 0], r2[0, 0]) - math.atan2(r[1, 0], r[0, 0]))
        r, t = r2, t2
        if d_t < 1e-6 and d_r < 1e-7 and k > iteraciones // 2:
            break
    # Fase 2: punto a línea.
    normal = _normales(dst)
    for _ in range(int(iteraciones_linea)):
        p = src @ r.T + t
        idx, dist = _rejilla_vecinos(p, dst)
        conservar = _seleccion(dist, dist_max_fin, recorte)
        if conservar is None:
            break
        conservar = conservar[np.abs(normal[idx[conservar]]).sum(axis=1) > 0]
        if len(conservar) < 10:
            break
        pp, qq, nn = p[conservar], dst[idx[conservar]], normal[idx[conservar]]
        res = (nn * (pp - qq)).sum(axis=1)
        jac = np.column_stack((nn[:, 0], nn[:, 1], -nn[:, 0] * pp[:, 1] + nn[:, 1] * pp[:, 0]))
        sol, *_ = np.linalg.lstsq(jac, -res, rcond=None)
        dth = float(sol[2])
        cd, sd = math.cos(dth), math.sin(dth)
        rd = np.array([[cd, -sd], [sd, cd]])
        r, t = rd @ r, rd @ t + sol[:2]
        iters += 1
        if abs(sol[0]) + abs(sol[1]) < 1e-6 and abs(dth) < 1e-7:
            break
    idx, dist = _rejilla_vecinos(src @ r.T + t, dst)
    conservar = _seleccion(dist, dist_max_fin, recorte)
    rmse = float('inf') if conservar is None else float(np.sqrt(np.mean(dist[conservar] ** 2)))
    inliers = float(np.mean(dist < dist_inlier))
    return {'dx': float(t[0]), 'dy': float(t[1]), 'dth': envolver(math.atan2(r[1, 0], r[0, 0])),
            'rmse': rmse, 'inliers': inliers, 'iteraciones': iters, 'ok': True}


def _coste_icp(res):
    if not res['ok'] or not math.isfinite(res['rmse']):
        return float('inf')
    return res['rmse'] * (1.0 + 3.0 * (1.0 - res['inliers']))


def icp_multiinicio(fuente, destino, inicial=None, angulos=None, **kw):
    """ICP desde varios arranques; devuelve el de menor coste (rmse penalizado por inliers).

    Con ``inicial`` (p. ej. la estimación de la odometría) se prueba primero; los demás
    arranques (rejilla de giros) solo se prueban mientras el resultado no sea válido."""
    mejor = None
    if inicial is not None:
        mejor = icp_2d(fuente, destino, inicial=inicial, **kw)
        if mejor['ok'] and mejor['rmse'] < ICP_RMSE_MAX and mejor['inliers'] >= ICP_INLIERS_MIN:
            return mejor
    if angulos is None:
        angulos = [0.0] + [sgn * a for a in (0.2, 0.4, 0.6, 0.9, 1.3, 1.8, 2.4, 3.0)
                           for sgn in (1, -1)]
    base = inicial if inicial is not None else (0.0, 0.0, 0.0)
    for a in angulos:
        cand = icp_2d(fuente, destino, inicial=(base[0], base[1], a), **kw)
        if mejor is None or _coste_icp(cand) < _coste_icp(mejor):
            mejor = cand
        if (mejor['ok'] and mejor['rmse'] < ICP_RMSE_MAX
                and mejor['inliers'] >= ICP_INLIERS_MIN):
            break           # ya es bueno: no hace falta seguir probando arranques
    return mejor


# ---------------------------------------------------------------------------
# Factores
# ---------------------------------------------------------------------------
def factor_lineal(dist_verdad, dist_fuente):
    """k_lin = distancia verdadera / distancia de la fuente (None si la fuente no se movió)."""
    if dist_fuente is None or abs(dist_fuente) < 1e-6:
        return None
    return dist_verdad / dist_fuente


def factor_angular(ang_verdad, ang_fuente):
    """k_ang = ángulo verdadero / ángulo de la fuente (con signo)."""
    if ang_fuente is None or abs(ang_fuente) < 1e-6:
        return None
    return ang_verdad / ang_fuente


def deriva_lateral_por_metro(dy, dist):
    """Desplazamiento lateral (m, marco de la base, + a la izquierda) por metro recorrido."""
    if abs(dist) < 1e-6:
        return None
    return dy / abs(dist)


def resolver_giro_completo(residuo_icp, ang_fuente, vueltas_nominales=None):
    """Ángulo verdadero de un giro de ~±360° dado el residuo del ICP (en (-pi, pi]).

    El ICP solo ve el giro módulo 2π: verdadero = 2π·n + residuo. El entero n se elige
    para que el resultado quede lo más cerca posible de lo que dice la fuente
    (odometría o IMU). ``vueltas_nominales`` (p. ej. +1 / -1) solo se usa si no hay fuente.
    """
    residuo = envolver(residuo_icp)
    if ang_fuente is None:
        n = 0 if vueltas_nominales is None else int(vueltas_nominales)
    else:
        n = int(round((ang_fuente - residuo) / DOS_PI))
    return DOS_PI * n + residuo


def media_ida_vuelta(k1, k2, tolerancia=COHERENCIA_MAX):
    """(media, coherente, diferencia_relativa). Coherente si |k1-k2| / media < tolerancia."""
    if k1 is None or k2 is None:
        return None, False, None
    media = 0.5 * (k1 + k2)
    if abs(media) < 1e-9:
        return media, False, None
    dif = abs(k1 - k2) / abs(media)
    return media, dif < tolerancia, dif


def validar_icp(res, rmse_max=ICP_RMSE_MAX, inliers_min=ICP_INLIERS_MIN):
    """(ok, motivos) para un resultado de ICP."""
    motivos = []
    if not res.get('ok', True) or not math.isfinite(res['rmse']):
        motivos.append('ICP sin solución (pocos puntos con correspondencia)')
    else:
        if res['rmse'] > rmse_max:
            motivos.append('rmse %.3f m > %.3f m' % (res['rmse'], rmse_max))
        if res['inliers'] < inliers_min:
            motivos.append('inliers %.0f %% < %.0f %%' % (100 * res['inliers'], 100 * inliers_min))
    return not motivos, motivos


# ---------------------------------------------------------------------------
# Recomendaciones (solo recomienda; nunca escribe parámetros)
# ---------------------------------------------------------------------------
def recomendar(k_lin_ruedas, k_ang_ruedas, k_ang_imu, rps_calib, track_width, gyro_scale):
    """Valores nuevos sugeridos. Cada clave es None si falta el factor necesario.

    rps_calib_nuevo   = rps_calib / k_lin_ruedas
    track_width_nuevo = track_width · k_lin_ruedas / k_ang_ruedas   (junto con la anterior)
    gyro_scale_nuevo  = gyro_scale · k_ang_imu    (k_ang_imu = θ_verdadero / θ_imu)
    """
    rec = {'rps_calib': None, 'track_width': None, 'gyro_scale': None}
    if k_lin_ruedas is not None and k_lin_ruedas > 0:
        rec['rps_calib'] = rps_calib / k_lin_ruedas
        if k_ang_ruedas is not None and k_ang_ruedas > 0:
            rec['track_width'] = track_width * k_lin_ruedas / k_ang_ruedas
    if k_ang_imu is not None and k_ang_imu > 0:
        rec['gyro_scale'] = gyro_scale * k_ang_imu
    return rec


# ---------------------------------------------------------------------------
# Precondiciones
# ---------------------------------------------------------------------------
def _dir_adelante(laser):
    """Ángulo, en el marco del LIDAR, de la dirección +X de la base."""
    return envolver(-laser[2])


def _sector(angulos, centro, semiancho):
    d = np.abs(((np.asarray(angulos) - centro + math.pi) % DOS_PI) - math.pi)
    return d <= semiancho


def distancia_frontal(rangos, angulos, laser=(0.0, 0.0, 0.0), centro_base=0.0,
                      semiancho=FRENTE_SECTOR, range_min=0.0, range_max=float('inf')):
    """(mediana, mínima, n_puntos) de los rangos válidos en un sector de la base."""
    r = np.asarray(rangos, dtype=float)
    ok = rangos_validos(r, range_min, range_max) & _sector(
        angulos, envolver(centro_base - laser[2]), semiancho)
    if not ok.any():
        return None, None, 0
    return float(np.median(r[ok])), float(r[ok].min()), int(ok.sum())


def hay_obstaculo_cerca(rangos, angulos, umbral, laser=(0.0, 0.0, 0.0), centro_base=0.0,
                        semiancho=math.radians(20.0), min_rayos=2, range_min=0.0,
                        range_max=float('inf')):
    """True si al menos ``min_rayos`` válidos del sector están a menos de ``umbral``."""
    r = np.asarray(rangos, dtype=float)
    ok = rangos_validos(r, range_min, range_max) & _sector(
        angulos, envolver(centro_base - laser[2]), semiancho)
    return int((r[ok] < umbral).sum()) >= min_rayos


def comprobar_precondiciones(rangos, angulos, laser=(0.0, 0.0, 0.0), avance=0.5,
                             hueco_min=HUECO_MIN, frente_min=FRENTE_MIN,
                             frente_max=FRENTE_MAX, parada=PARADA_FRENTE,
                             min_puntos_total=100, fraccion_valida_min=0.30,
                             range_min=0.0, range_max=float('inf')):
    """(ok, mensajes, datos). Si ok es False NO se debe mover el robot.

    1. Escaneo válido: suficientes rayos válidos.
    2. Hueco libre >= hueco_min alrededor (todas las direcciones).
    3. Obstáculo delante entre frente_min y frente_max con suficientes puntos.
    4. Se puede avanzar ``avance`` sin bajar de ``parada`` (con margen del 20 %): el
       obstáculo debe estar al menos a avance·1,2 + parada. Es más exigente que
       frente_min y es lo que de verdad evita que el avance aborte.
    """
    r = np.asarray(rangos, dtype=float)
    ok_r = rangos_validos(r, range_min, range_max)
    msgs = []
    datos = {'rayos': int(len(r)), 'validos': int(ok_r.sum()), 'hueco_min_medido': None,
             'frente_mediana': None, 'frente_puntos': 0, 'frente_min_efectivo': None}
    if len(r) == 0 or ok_r.sum() < min_puntos_total or ok_r.mean() < fraccion_valida_min:
        msgs.append('escaneo no válido: %d rayos válidos de %d (mínimo %d y %.0f %%)'
                    % (ok_r.sum(), len(r), min_puntos_total, 100 * fraccion_valida_min))
        return False, msgs, datos
    hueco = float(r[ok_r].min())
    datos['hueco_min_medido'] = hueco
    if hueco < hueco_min:
        msgs.append('no hay hueco libre para girar: obstáculo a %.2f m (mínimo %.2f m)'
                    % (hueco, hueco_min))
    med, _, n = distancia_frontal(r, angulos, laser, 0.0, range_min=range_min,
                                  range_max=range_max)
    datos['frente_mediana'], datos['frente_puntos'] = med, n
    if med is None or n < FRENTE_PUNTOS_MIN:
        msgs.append('no hay obstáculo medible delante (%d puntos, mínimo %d)'
                    % (n, FRENTE_PUNTOS_MIN))
    else:
        if not frente_min <= med <= frente_max:
            msgs.append('obstáculo delante a %.2f m: fuera de %.1f–%.1f m'
                        % (med, frente_min, frente_max))
        efectivo = avance * MARGEN_AVANCE + parada
        datos['frente_min_efectivo'] = efectivo
        if med < efectivo:
            msgs.append('obstáculo delante a %.2f m: avanzar %.2f m dejaría menos de %.2f m '
                        '(hace falta >= %.2f m)' % (med, avance, parada, efectivo))
    return not msgs, msgs, datos
