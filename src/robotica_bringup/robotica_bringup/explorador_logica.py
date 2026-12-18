"""Lógica pura (numpy, sin rclpy) de la exploración autónoma por fronteras.

Piezas:
  - Rejilla: mapa de ocupación (convención OccupancyGrid, fila = y).
  - transitable / distancias_desde / fronteras / elegir_meta: geometría vectorizada.
  - MaquinaExploracion: máquina de estados sin ROS (reloj y acciones inyectados:
    cada entrada recibe el tiempo `t` y devuelve la lista de acciones a ejecutar).

Idea (heredada del prototipo docs/exploracion): una frontera es suelo libre pegado a
lo desconocido; se elige una posición ALCANZABLE desde la que se vea el máximo de
frontera, puntuando visibles / (1 + distancia/escala), y siempre dejando reserva
para volver al punto de salida.
"""

import heapq
import math
import time
from dataclasses import dataclass, field, fields
from typing import List, Optional, Tuple

import numpy as np

INF = float('inf')
SQ2 = math.sqrt(2.0)


# --------------------------------------------------------------------------
# Parámetros
# --------------------------------------------------------------------------
@dataclass
class Parametros:
    # radio_robot + margen = robot_radius del costmap global de Nav2 (0,24): si el
    # explorador exige más holgura que el planificador, da por inalcanzable lo que Nav2
    # sí alcanza (con 0,28, un paso de 0,6 m dejaba fuera media casa); si exige menos,
    # manda metas que Nav2 rechaza. test_radios_coherentes lo comprueba.
    radio_robot: float = 0.20
    margen: float = 0.04
    umbral_libre: int = 25
    umbral_ocupado: int = 65
    min_frontera_celdas: int = 8
    alcance_sensor: float = 2.5
    escala_m: float = 3.0
    radio_lista_negra: float = 0.5
    # Una frontera cuyas metas fallan `fallos_para_aparcar` veces (dentro de `radio_grupo_m`
    # de su centroide) se aparca; se vuelve a intentar una sola vez, al final.
    fallos_para_aparcar: int = 2
    # Una meta que Nav2 rechaza en menos de `fallo_rapido_s` no dice nada de la frontera
    # (suele ser la TF del SLAM atrasada un momento): se espera y se reintenta sin castigarla,
    # hasta `max_fallos_rapidos` seguidos.
    fallo_rapido_s: float = 3.0
    max_fallos_rapidos: int = 3
    espera_reintento_s: float = 5.0
    radio_grupo_m: float = 1.0
    dist_min_meta: float = 0.4
    timeout_meta_s: float = 90.0
    sin_progreso_s: float = 30.0
    progreso_min_m: float = 0.10
    replanificar_s: float = 5.0
    tiempo_max_s: float = 900.0
    distancia_max_m: float = 100.0
    factor_reserva: float = 1.3
    volver_al_final: bool = True
    reintentos_volver: int = 2
    espera_mapa_s: float = 60.0
    # Rendimiento de elegir_meta
    paso_candidatos: int = 3        # celdas entre candidatos
    max_candidatos: int = 3000
    max_puntos_frontera: int = 300  # puntos de frontera muestreados para la visibilidad

    @classmethod
    def desde_dict(cls, d):
        nombres = {f.name for f in fields(cls)}
        return cls(**{k: v for k, v in d.items() if k in nombres})


# --------------------------------------------------------------------------
# Rejilla
# --------------------------------------------------------------------------
@dataclass
class Rejilla:
    data: np.ndarray          # [alto, ancho], fila = y
    res: float
    origen_x: float
    origen_y: float

    def __post_init__(self):
        self.data = np.asarray(self.data)
        if self.data.ndim != 2:
            raise ValueError('data debe ser 2D [alto, ancho]')
        if self.res <= 0:
            raise ValueError('res debe ser > 0')

    @classmethod
    def desde_occupancy(cls, ancho, alto, res, origen_x, origen_y, datos,
                        origen_yaw=0.0):
        """Construye desde los campos de un OccupancyGrid (datos: lista plana fila-mayor)."""
        if abs(origen_yaw) > 1e-3:
            raise ValueError('origen con yaw != 0 no soportado (%.4f rad)' % origen_yaw)
        arr = np.asarray(datos, dtype=np.int16)
        if arr.size != ancho * alto:
            raise ValueError('data no coincide con ancho*alto')
        return cls(arr.reshape(alto, ancho).astype(np.int8), float(res),
                   float(origen_x), float(origen_y))

    @property
    def alto(self):
        return self.data.shape[0]

    @property
    def ancho(self):
        return self.data.shape[1]

    def mundo_a_celda(self, x, y):
        """(x, y) en metros -> (fila, col) enteros (puede quedar fuera de la rejilla)."""
        col = int(math.floor((x - self.origen_x) / self.res))
        fila = int(math.floor((y - self.origen_y) / self.res))
        return fila, col

    def celda_a_mundo(self, fila, col):
        """Centro de la celda -> (x, y) en metros."""
        return (self.origen_x + (col + 0.5) * self.res,
                self.origen_y + (fila + 0.5) * self.res)

    def dentro(self, fila, col):
        return 0 <= fila < self.alto and 0 <= col < self.ancho

    def libre(self, p):
        d = self.data
        return (d >= 0) & (d <= p.umbral_libre)

    def ocupado(self, p):
        return self.data >= p.umbral_ocupado

    def desconocido(self, p):
        # Negativo o intermedio (entre umbrales) cuenta como desconocido.
        return ~self.libre(p) & ~self.ocupado(p)


# --------------------------------------------------------------------------
# Geometría vectorizada
# --------------------------------------------------------------------------
def _dilatar(mascara, radio_celdas, fuera=True):
    """Dilata `mascara` con un disco (distancia estricta < radio_celdas).
    Fuera de la rejilla se considera `fuera` (True = bloqueado)."""
    h, w = mascara.shape
    R = int(math.ceil(radio_celdas))
    if R <= 0:
        return mascara.copy()
    pad = np.pad(mascara, R, mode='constant', constant_values=fuera)
    out = np.zeros_like(mascara, dtype=bool)
    r2 = radio_celdas * radio_celdas
    for dy in range(-R, R + 1):
        for dx in range(-R, R + 1):
            if dx * dx + dy * dy < r2:
                out |= pad[R + dy:R + dy + h, R + dx:R + dx + w]
    return out


def transitable(rejilla, radio, margen, p=None):
    """Celdas libres cuyo centro está a >= radio+margen de toda celda ocupada o
    desconocida (y del borde del mapa). Bloquea huecos estrechos y planificar a ciegas."""
    p = p or Parametros()
    libre = rejilla.libre(p)
    bloqueado = ~libre            # ocupado o desconocido (o intermedio)
    r_celdas = (radio + margen) / rejilla.res
    return libre & ~_dilatar(bloqueado, r_celdas, fuera=True)


def distancias_desde(trans, celda, res=0.05, snap_m=0.3):
    """Dijkstra 8-vecinos (coste 1 y sqrt2) sobre `trans`. Devuelve metros (inf si
    inalcanzable). Si `celda` no es transitable parte de la transitable más cercana
    a <= snap_m."""
    h, w = trans.shape
    out_inf = np.full((h, w), INF)
    f, c = int(celda[0]), int(celda[1])
    if not (0 <= f < h and 0 <= c < w and trans[f, c]):
        rs = int(math.ceil(snap_m / res))
        f0, f1 = max(0, f - rs), min(h, f + rs + 1)
        c0, c1 = max(0, c - rs), min(w, c + rs + 1)
        if f0 >= f1 or c0 >= c1:
            return out_inf
        sub = trans[f0:f1, c0:c1]
        ff, cc = np.nonzero(sub)
        if ff.size == 0:
            return out_inf
        d2 = (ff + f0 - f) ** 2 + (cc + c0 - c) ** 2
        k = int(np.argmin(d2))
        if d2[k] > rs * rs:
            return out_inf
        f, c = int(ff[k] + f0), int(cc[k] + c0)

    W = w + 2
    tr = np.zeros((h + 2, W), dtype=bool)
    tr[1:-1, 1:-1] = trans
    ok = tr.ravel().tolist()
    dist = [INF] * ((h + 2) * W)
    offs = ((-W - 1, SQ2), (-W, 1.0), (-W + 1, SQ2), (-1, 1.0),
            (1, 1.0), (W - 1, SQ2), (W, 1.0), (W + 1, SQ2))
    s = (f + 1) * W + (c + 1)
    dist[s] = 0.0
    heap = [(0.0, s)]
    pop, push = heapq.heappop, heapq.heappush
    while heap:
        d, i = pop(heap)
        if d > dist[i]:
            continue
        for o, cost in offs:
            j = i + o
            if ok[j]:
                nd = d + cost
                if nd < dist[j]:
                    dist[j] = nd
                    push(heap, (nd, j))
    arr = np.array(dist).reshape(h + 2, W)[1:-1, 1:-1]
    return arr * res


@dataclass
class Grupo:
    celdas: np.ndarray        # [n, 2] (fila, col)
    centroide: Tuple[float, float]
    tam: int


def _mascara_frontera(rejilla, p):
    libre = rejilla.libre(p)
    desc = rejilla.desconocido(p)
    vec = np.zeros_like(libre)
    vec[1:, :] |= desc[:-1, :]
    vec[:-1, :] |= desc[1:, :]
    vec[:, 1:] |= desc[:, :-1]
    vec[:, :-1] |= desc[:, 1:]
    return libre & vec


def fronteras(rejilla, min_celdas=8, p=None):
    """Grupos 8-conexos de celdas libres con algún 4-vecino desconocido."""
    p = p or Parametros()
    mask = _mascara_frontera(rejilla, p)
    ff, cc = np.nonzero(mask)
    if ff.size == 0:
        return []
    w = rejilla.ancho
    pendientes = set((ff * w + cc).tolist())
    grupos = []
    vec8 = ((-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1))
    while pendientes:
        ini = pendientes.pop()
        pila = [ini]
        miembros = [ini]
        while pila:
            k = pila.pop()
            fk, ck = divmod(k, w)
            for df, dc in vec8:
                fn, cn = fk + df, ck + dc
                if 0 <= cn < w:
                    kn = fn * w + cn
                    if kn in pendientes:
                        pendientes.discard(kn)
                        pila.append(kn)
                        miembros.append(kn)
        if len(miembros) < min_celdas:
            continue
        m = np.array(miembros)
        celdas = np.stack([m // w, m % w], axis=1)
        fm, cm = celdas[:, 0].mean(), celdas[:, 1].mean()
        cx, cy = rejilla.celda_a_mundo(fm, cm)
        grupos.append(Grupo(celdas, (float(cx), float(cy)), int(len(miembros))))
    grupos.sort(key=lambda g: -g.tam)
    return grupos


def grupo_sigue_existiendo(rejilla, puntos_xy, p):
    """¿Quedan fronteras en el mapa nuevo alrededor de los puntos (mundo) de un grupo?"""
    if puntos_xy is None or len(puntos_xy) == 0:
        return False
    mask = _mascara_frontera(rejilla, p)
    zona = np.zeros_like(mask)
    for x, y in puntos_xy:
        f, c = rejilla.mundo_a_celda(x, y)
        if rejilla.dentro(f, c):
            zona[f, c] = True
    zona = _dilatar(zona, 2.5, fuera=False)
    return int((mask & zona).sum()) >= min(3, len(puntos_xy))


@dataclass
class Meta:
    x: float
    y: float
    yaw: float
    puntuacion: float = 0.0
    grupo_id: int = -1
    distancia_m: float = 0.0
    n_fronteras: int = 0                 # grupos de frontera pendientes al elegir
    puntos_grupo: Optional[np.ndarray] = field(default=None, repr=False)  # [n,2] mundo
    centroide_grupo: Optional[Tuple[float, float]] = None


def _celda_cercana(trans, f, c, rs):
    """Celda transitable más cercana a (f,c) dentro de rs celdas, o None."""
    h, w = trans.shape
    if 0 <= f < h and 0 <= c < w and trans[f, c]:
        return f, c
    f0, f1 = max(0, f - rs), min(h, f + rs + 1)
    c0, c1 = max(0, c - rs), min(w, c + rs + 1)
    if f0 >= f1 or c0 >= c1:
        return None
    ff, cc = np.nonzero(trans[f0:f1, c0:c1])
    if ff.size == 0:
        return None
    d2 = (ff + f0 - f) ** 2 + (cc + c0 - c) ** 2
    k = int(np.argmin(d2))
    if d2[k] > rs * rs:
        return None
    return int(ff[k] + f0), int(cc[k] + c0)


def _pares_visibles(libre, cand, pts, alcance_celdas, trozo=20000):
    """Devuelve (idx_cand, idx_pts) de los pares a <= alcance con línea de vista libre
    (todas las celdas intermedias libres)."""
    dr = pts[None, :, 0] - cand[:, None, 0]
    dc = pts[None, :, 1] - cand[:, None, 1]
    d2 = dr * dr + dc * dc
    ci, pi = np.nonzero((d2 <= alcance_celdas ** 2) & (d2 > 0))
    if ci.size == 0:
        return ci, pi
    h, w = libre.shape
    r0 = cand[ci, 0].astype(np.float64)
    c0 = cand[ci, 1].astype(np.float64)
    vr = (pts[pi, 0] - cand[ci, 0]).astype(np.float64)
    vc = (pts[pi, 1] - cand[ci, 1]).astype(np.float64)
    visible = np.ones(ci.size, dtype=bool)
    for a in range(0, ci.size, trozo):
        b = min(ci.size, a + trozo)
        n = int(math.ceil(math.sqrt(d2[ci[a:b], pi[a:b]].max())))
        if n < 2:
            continue
        ts = (np.arange(1, n) / n)[None, :]
        rr = np.rint(r0[a:b, None] + ts * vr[a:b, None]).astype(np.intp)
        cc = np.rint(c0[a:b, None] + ts * vc[a:b, None]).astype(np.intp)
        np.clip(rr, 0, h - 1, out=rr)
        np.clip(cc, 0, w - 1, out=cc)
        visible[a:b] = libre[rr, cc].all(axis=1)
    return ci[visible], pi[visible]


def elegir_meta(rejilla, pose_robot, casa, lista_negra, params,
                presupuesto_m=INF, grupos_ignorados=(), diagnostico=None):
    """Elige la mejor posición desde la que observar fronteras.

    pose_robot, casa: (x, y, yaw). lista_negra: lista de (x, y). grupos_ignorados: lista de
    (x, y) o (x, y, radio); sin radio se usa radio_lista_negra.
    Devuelve (Meta | None, motivo). motivo = '' si hay meta; si no:
      'sin_fronteras'   no hay grupos de frontera (mapa explorado)
      'robot_atrapado'  el robot no tiene celda transitable cerca
      'sin_alcanzables' hay fronteras pero ninguna observable desde un sitio alcanzable
      'sin_reserva'     las hay, pero no queda presupuesto para ir y volver
    """
    if diagnostico is not None:
        diagnostico.clear()
    p = params
    res = rejilla.res
    ign = [(q[0], q[1], q[2] if len(q) > 2 else p.radio_lista_negra) for q in grupos_ignorados]
    grupos = [g for g in fronteras(rejilla, p.min_frontera_celdas, p)
              if not any(math.hypot(g.centroide[0] - gx, g.centroide[1] - gy) < gr
                         for gx, gy, gr in ign)]
    n_grupos = len(grupos)
    if n_grupos == 0:
        return None, 'sin_fronteras'

    trans = transitable(rejilla, p.radio_robot, p.margen, p)
    rs = int(math.ceil(0.3 / res))
    fr, cr = rejilla.mundo_a_celda(pose_robot[0], pose_robot[1])
    inicio = _celda_cercana(trans, fr, cr, rs)
    if inicio is None:
        return None, 'robot_atrapado'
    d_rob = distancias_desde(trans, inicio, res, 0.0)
    fh, ch = rejilla.mundo_a_celda(casa[0], casa[1])
    home = _celda_cercana(trans, fh, ch, rs)
    d_casa = distancias_desde(trans, home, res, 0.0) if home is not None else None

    # --- Candidatos: transitables alcanzables, en retícula
    alcanzable = trans & np.isfinite(d_rob)
    paso = max(1, int(p.paso_candidatos))
    while True:
        ret = np.zeros_like(alcanzable)
        ret[::paso, ::paso] = True
        cf, cc_ = np.nonzero(alcanzable & ret)
        if cf.size <= p.max_candidatos:
            break
        paso += 1
    if cf.size == 0:
        return None, 'sin_alcanzables'
    cand = np.stack([cf, cc_], axis=1)
    d_cand = d_rob[cf, cc_]
    xs = rejilla.origen_x + (cc_ + 0.5) * res
    ys = rejilla.origen_y + (cf + 0.5) * res

    # --- Puntos de frontera muestreados (con peso = nº de celdas que representan)
    total = sum(g.tam for g in grupos)
    k = max(1, int(math.ceil(total / float(p.max_puntos_frontera))))
    pts_l, gid_l = [], []
    for gi, g in enumerate(grupos):
        sel = g.celdas[::k]
        pts_l.append(sel)
        gid_l.append(np.full(len(sel), gi, dtype=np.intp))
    pts = np.concatenate(pts_l)
    gid = np.concatenate(gid_l)

    libre = rejilla.libre(p)
    ci, pi = _pares_visibles(libre, cand, pts, p.alcance_sensor / res)
    if ci.size == 0:
        return None, 'sin_alcanzables'
    G = n_grupos
    vis = np.bincount(ci * G + gid[pi], minlength=len(cand) * G).reshape(len(cand), G)
    vis = vis * float(k)
    vis_total = vis.sum(axis=1)

    # --- Exclusiones
    valido = vis_total > 0
    if len(lista_negra):
        ln = np.asarray(lista_negra, dtype=np.float64).reshape(-1, 2)
        dmin = np.sqrt((xs[:, None] - ln[None, :, 0]) ** 2 +
                       (ys[:, None] - ln[None, :, 1]) ** 2).min(axis=1)
        valido &= dmin >= p.radio_lista_negra
    valido &= np.hypot(xs - pose_robot[0], ys - pose_robot[1]) >= p.dist_min_meta
    if not valido.any():
        return None, 'sin_alcanzables'
    if d_casa is not None:
        d_vuelta = d_casa[cf, cc_]
        reserva_ok = (d_cand + d_vuelta) <= presupuesto_m
    else:
        reserva_ok = np.zeros(len(cand), dtype=bool)
    if diagnostico is not None and not np.any(valido & reserva_ok):
        costes = (d_cand + d_vuelta)[valido] if d_casa is not None else np.array([])
        finitos = costes[np.isfinite(costes)]
        diagnostico.update({
            'causa': 'presupuesto_insuficiente' if finitos.size else 'ruta_casa_ausente',
            'presupuesto_m': float(presupuesto_m) if math.isfinite(presupuesto_m) else None,
            'minimo_ida_vuelta_m': float(finitos.min()) if finitos.size else None,
        })
    valido &= reserva_ok
    if not valido.any():
        return None, 'sin_reserva'

    punt = np.where(valido, vis_total / (1.0 + d_cand / p.escala_m), -1.0)
    # Desempate: menor distancia
    mejor = int(np.lexsort((d_cand, -punt))[0])
    g_idx = int(np.argmax(vis[mejor]))
    g = grupos[g_idx]
    yaw = math.atan2(g.centroide[1] - ys[mejor], g.centroide[0] - xs[mejor])
    pm = np.array([rejilla.celda_a_mundo(a, b) for a, b in g.celdas[::max(1, len(g.celdas) // 60)]])
    return Meta(float(xs[mejor]), float(ys[mejor]), float(yaw), float(punt[mejor]),
                g_idx, float(d_cand[mejor]), n_grupos, pm, g.centroide), ''


# --------------------------------------------------------------------------
# Máquina de estados
# --------------------------------------------------------------------------
INACTIVO, ELIGIENDO, NAVEGANDO, VOLVIENDO = 'inactivo', 'eligiendo', 'navegando', 'volviendo'
TERMINADO, CANCELADO, FALLO = 'terminado', 'cancelado', 'fallo'
ACTIVOS = (ELIGIENDO, NAVEGANDO, VOLVIENDO)


class MaquinaExploracion:
    """Máquina de estados de la exploración. Sin ROS ni reloj propio: cada entrada
    recibe `t` (segundos) y devuelve una lista de acciones:
        ('enviar_meta', Meta)   mandar la meta a Nav2 (sustituye a la anterior)
        ('cancelar_meta',)      cancelar la meta activa
    El llamador debe ignorar el resultado de metas ya canceladas/sustituidas."""

    def __init__(self, params=None, elegir=None):
        self.p = params or Parametros()
        self._elegir = elegir or elegir_meta   # inyectable para pruebas
        self._reset()

    def _reset(self):
        self.estado = INACTIVO
        self.motivo = ''
        self.casa = None
        self.rejilla = None
        self.mapa_nuevo = False
        self.x = self.y = self.yaw = None
        self.meta = None
        self.t_inicio = 0.0
        self.t_meta = 0.0
        self.t_replan = 0.0
        self.ref_pos = None
        self.ref_t = 0.0
        self.lista_negra = []
        self.visitados = []          # [cx, cy, n] grupos ya visitados con éxito
        self.fallos_grupo = []       # [cx, cy, n] grupos con metas fallidas
        self.segunda_pasada = False
        self.fallos_rapidos = 0
        self.t_espera = 0.0
        self.casa_pendiente = False  # reenviar la vuelta a casa cuando pase t_espera
        self.metas_ok = 0
        self.metas_fallidas = 0
        self.distancia_m = 0.0
        self.fronteras_pendientes = 0
        self.ms_eleccion = 0.0
        self.reintentos = 0
        self.tiempo_s = 0.0
        self._t_ultimo = 0.0
        self.motivo_vuelta = ''
        self.diagnostico_sin_reserva = None

    # ---- entradas -------------------------------------------------------
    def iniciar(self, pose, t):
        if self.estado in ACTIVOS:
            return []
        rej = self.rejilla
        self._reset()
        self.rejilla = rej
        self.x, self.y, self.yaw = pose
        self.casa = (float(pose[0]), float(pose[1]), float(pose[2]))
        self.t_inicio = t
        self._t_ultimo = t
        self.estado = ELIGIENDO
        self.motivo = 'iniciado'
        self.mapa_nuevo = rej is not None
        self.ref_pos, self.ref_t = (self.x, self.y), t
        return []

    def cancelar(self, t):
        if self.estado not in ACTIVOS:
            return []
        self._actualizar_tiempo(t)
        self.estado = CANCELADO
        self.motivo = 'cancelado_por_usuario'
        self.diagnostico_sin_reserva = None
        self.meta = None
        return [('cancelar_meta',)]

    def volver(self, t):
        if self.estado not in (ELIGIENDO, NAVEGANDO):
            return []
        self._actualizar_tiempo(t)
        return self._iniciar_vuelta('volver_solicitado', t, cancelar=self.estado == NAVEGANDO)

    def fallar(self, motivo, t):
        """Fuerza el estado fallo (p. ej. servidor de acción no disponible)."""
        acc = [('cancelar_meta',)] if self.estado in (NAVEGANDO, VOLVIENDO) else []
        self._actualizar_tiempo(t)
        self.estado = FALLO
        self.motivo = motivo
        self.diagnostico_sin_reserva = None
        self.meta = None
        return acc

    def nuevo_mapa(self, rejilla):
        self.rejilla = rejilla
        self.mapa_nuevo = True

    def pose(self, x, y, yaw, t):
        if self.estado in (NAVEGANDO, VOLVIENDO, ELIGIENDO) and self.x is not None:
            self.distancia_m += math.hypot(x - self.x, y - self.y)
        self.x, self.y, self.yaw = x, y, yaw
        if self.ref_pos is None or math.hypot(x - self.ref_pos[0], y - self.ref_pos[1]) \
                >= self.p.progreso_min_m:
            self.ref_pos, self.ref_t = (x, y), t
        return []

    def resultado_meta(self, ok, t):
        self._actualizar_tiempo(t)
        if self.estado == NAVEGANDO:
            m = self.meta
            self.meta = None
            rapido = (not ok and t - self.t_meta < self.p.fallo_rapido_s
                      and self.fallos_rapidos < self.p.max_fallos_rapidos)
            if ok:
                self.metas_ok += 1
                self.fallos_rapidos = 0
                self._registrar_visita(m)
            elif rapido:
                self.fallos_rapidos += 1
                self.t_espera = t + self.p.espera_reintento_s
            else:
                self.metas_fallidas += 1
                self.fallos_rapidos = 0
                self._a_lista_negra(m)
                self._registrar_fallo(m)
            self.estado = ELIGIENDO
            self.motivo = 'meta_ok' if ok else ('fallo_rapido' if rapido else 'meta_fallida')
            self.mapa_nuevo = True
            self.ref_pos, self.ref_t = (self.x, self.y), t
            return []
        if self.estado == VOLVIENDO:
            if ok:
                self.estado = TERMINADO
                self.meta = None
                self.motivo = self.motivo_vuelta or 'en_casa'
                return []
            self.reintentos += 1
            if self.reintentos > self.p.reintentos_volver:
                self.estado = FALLO
                self.motivo = 'fallo_al_volver'
                self.meta = None
                return []
            # Reintento tras una espera: un rechazo inmediato suele ser transitorio.
            self.casa_pendiente = True
            self.t_espera = t + self.p.espera_reintento_s
            return []
        return []

    def tick(self, t):
        self._actualizar_tiempo(t)
        if self.estado == ELIGIENDO:
            return self._tick_eligiendo(t)
        if self.estado == NAVEGANDO:
            return self._tick_navegando(t)
        if self.estado == VOLVIENDO:
            return self._tick_volviendo(t)
        return []

    # ---- internos -------------------------------------------------------
    def _actualizar_tiempo(self, t):
        self._t_ultimo = t
        if self.estado in ACTIVOS:
            self.tiempo_s = t - self.t_inicio

    def _limite(self, t):
        if t - self.t_inicio > self.p.tiempo_max_s:
            return 'tiempo_max'
        if self.distancia_m > self.p.distancia_max_m:
            return 'distancia_max'
        return ''

    def _a_lista_negra(self, meta):
        if meta is not None:
            self.lista_negra.append((meta.x, meta.y))

    def _registrar_visita(self, meta):
        if meta is None or meta.centroide_grupo is None:
            return
        cx, cy = meta.centroide_grupo
        for v in self.visitados:
            if math.hypot(v[0] - cx, v[1] - cy) < self.p.radio_lista_negra:
                v[2] += 1
                return
        self.visitados.append([cx, cy, 1])

    def _registrar_fallo(self, meta):
        if meta is None or meta.centroide_grupo is None:
            return
        cx, cy = meta.centroide_grupo
        r = max(self.p.radio_lista_negra, self.p.radio_grupo_m)
        for v in self.fallos_grupo:
            if math.hypot(v[0] - cx, v[1] - cy) < r:
                v[2] += 1
                return
        self.fallos_grupo.append([cx, cy, 1])

    def _aparcados(self):
        return [(v[0], v[1]) for v in self.fallos_grupo
                if v[2] >= self.p.fallos_para_aparcar]

    def _ignorados(self):
        # Un grupo visitado con éxito 2 veces y que sigue ahí no se resuelve (p. ej. cristal).
        # Los aparcados por fallos se ignoran con un radio mayor (su centroide se desplaza).
        r = max(self.p.radio_lista_negra, self.p.radio_grupo_m)
        return ([(v[0], v[1]) for v in self.visitados if v[2] >= 2]
                + [(cx, cy, r) for cx, cy in self._aparcados()])

    def _presupuesto(self):
        return max(0.0, (self.p.distancia_max_m - self.distancia_m) / self.p.factor_reserva)

    def _tick_eligiendo(self, t):
        lim = self._limite(t)
        if lim:
            return self._iniciar_vuelta(lim, t, cancelar=False)
        if t < self.t_espera:
            return []
        if self.rejilla is None or self.x is None:
            if t - self.t_inicio > self.p.espera_mapa_s:
                self.estado = FALLO
                self.motivo = 'sin_mapa_o_pose'
            return []
        t0 = time.perf_counter()
        diagnostico = {}
        argumentos = (self.rejilla, (self.x, self.y, self.yaw), self.casa,
                      self.lista_negra, self.p, self._presupuesto(), self._ignorados())
        if self._elegir is elegir_meta:
            meta, motivo = self._elegir(*argumentos, diagnostico=diagnostico)
        else:
            meta, motivo = self._elegir(*argumentos)
        self.diagnostico_sin_reserva = diagnostico or None if motivo == 'sin_reserva' else None
        self.ms_eleccion = (time.perf_counter() - t0) * 1000.0
        self.mapa_nuevo = False
        if meta is None:
            if not self.segunda_pasada and self._aparcados():
                # Antes de volver, una segunda oportunidad a las fronteras aparcadas.
                self.segunda_pasada = True
                self.fallos_grupo = []
                self.motivo = 'segunda_pasada'
                self.mapa_nuevo = True
                return []
            if motivo == 'sin_fronteras':
                self.fronteras_pendientes = 0
            if self.p.volver_al_final:
                return self._iniciar_vuelta(motivo, t, cancelar=False)
            self.estado = TERMINADO
            self.motivo = motivo
            return []
        self.meta = meta
        self.fronteras_pendientes = meta.n_fronteras
        self.estado = NAVEGANDO
        self.motivo = 'navegando'
        self.t_meta = t
        self.t_replan = t
        self.ref_pos, self.ref_t = (self.x, self.y), t
        return [('enviar_meta', meta)]

    def _tick_navegando(self, t):
        lim = self._limite(t)
        if lim:
            return self._iniciar_vuelta(lim, t, cancelar=True)
        fallo = ''
        if t - self.t_meta > self.p.timeout_meta_s:
            fallo = 'timeout_meta'
        elif t - self.ref_t > self.p.sin_progreso_s:
            fallo = 'sin_progreso'
        if fallo:
            self.metas_fallidas += 1
            self._a_lista_negra(self.meta)
            self._registrar_fallo(self.meta)
            self.meta = None
            self.estado = ELIGIENDO
            self.motivo = fallo
            self.mapa_nuevo = True
            self.ref_pos, self.ref_t = (self.x, self.y), t
            return [('cancelar_meta',)]
        if t - self.t_replan >= self.p.replanificar_s:
            self.t_replan = t
            if self.mapa_nuevo and self.rejilla is not None:
                self.mapa_nuevo = False
                if not grupo_sigue_existiendo(self.rejilla, self.meta.puntos_grupo, self.p):
                    self.meta = None
                    self.estado = ELIGIENDO
                    self.motivo = 'frontera_explorada'
                    self.mapa_nuevo = True
                    self.ref_pos, self.ref_t = (self.x, self.y), t
                    return [('cancelar_meta',)]
        return []

    def _tick_volviendo(self, t):
        if self.casa_pendiente:
            if t < self.t_espera:
                return []
            self.casa_pendiente = False
            return self._enviar_casa(t)
        if t - self.t_meta > self.p.timeout_meta_s * 2 or \
                t - self.ref_t > self.p.sin_progreso_s:
            # Contamos como fallo de la vuelta
            acc = [('cancelar_meta',)]
            self.reintentos += 1
            if self.reintentos > self.p.reintentos_volver:
                self.estado = FALLO
                self.motivo = 'fallo_al_volver'
                self.meta = None
                return acc
            return acc + self._enviar_casa(t)
        return []

    def _iniciar_vuelta(self, motivo, t, cancelar):
        acc = [('cancelar_meta',)] if cancelar else []
        self.motivo_vuelta = motivo
        if motivo != 'sin_reserva':
            self.diagnostico_sin_reserva = None
        self.meta = None
        self.casa_pendiente = False
        if not self.p.volver_al_final and motivo not in ('volver_solicitado',):
            self.estado = TERMINADO
            self.motivo = motivo
            return acc
        self.estado = VOLVIENDO
        self.motivo = motivo
        self.reintentos = 0
        if self.x is not None and math.hypot(self.x - self.casa[0],
                                             self.y - self.casa[1]) < 0.25:
            self.estado = TERMINADO
            return acc
        return acc + self._enviar_casa(t)

    def _enviar_casa(self, t):
        self.meta = Meta(self.casa[0], self.casa[1], self.casa[2], 0.0, -1, 0.0,
                         self.fronteras_pendientes)
        self.t_meta = t
        self.ref_pos, self.ref_t = (self.x, self.y), t
        return [('enviar_meta', self.meta)]

    # ---- salida ---------------------------------------------------------
    def estado_dict(self):
        return {
            'estado': self.estado,
            'diagnostico_sin_reserva': self.diagnostico_sin_reserva,
            'motivo': self.motivo,
            'metas_ok': self.metas_ok,
            'metas_fallidas': self.metas_fallidas,
            'distancia_m': round(self.distancia_m, 2),
            'fronteras_pendientes': self.fronteras_pendientes,
            'tiempo_s': round(self.tiempo_s, 1),
            'ms_eleccion': round(self.ms_eleccion, 1),
            'reintentos_volver': self.reintentos,
            'lista_negra': len(self.lista_negra),
            'aparcados': len(self._aparcados()),
            'segunda_pasada': self.segunda_pasada,
            'fallos_rapidos': self.fallos_rapidos,
            'casa': None if self.casa is None else [round(v, 3) for v in self.casa],
            'meta': None if self.meta is None else
            [round(self.meta.x, 3), round(self.meta.y, 3), round(self.meta.yaw, 3)],
        }
