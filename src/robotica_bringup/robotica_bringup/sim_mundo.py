"""Logica pura (sin rclpy) del simulador diferencial 2D.

Contiene:
  - Mundo: paredes/muebles (segmentos) o mapa de ocupacion (PGM + YAML de Nav2),
    con trazado de rayos tipo LIDAR, colisiones, suelo alcanzable y cobertura.
  - BaseDiferencial: limites y rampas de aceleracion de la base, con timeout de
    consigna.
  - integrar: integracion exacta de la pose de un robot diferencial.
"""
import math
import os

import numpy as np


# ---------------------------------------------------------------------------
# Utilidades
# ---------------------------------------------------------------------------
def envolver(a):
    """Normaliza un angulo a (-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


def rect_a_segmentos(x0, y0, x1, y1):
    return [(x0, y0, x1, y0), (x1, y0, x1, y1), (x1, y1, x0, y1), (x0, y1, x0, y0)]


def leer_pgm(ruta):
    """Lee un PGM binario (P5, 8 bits, comentarios '#') -> uint8 [filas, cols].

    La fila 0 es la superior de la imagen.
    """
    with open(ruta, 'rb') as f:
        datos = f.read()
    pos = 0
    n_dat = len(datos)

    def token():
        nonlocal pos
        while True:
            while pos < n_dat and datos[pos:pos + 1].isspace():
                pos += 1
            if pos < n_dat and datos[pos:pos + 1] == b'#':
                while pos < n_dat and datos[pos] not in (10, 13):
                    pos += 1
            else:
                break
        ini = pos
        while pos < n_dat and not datos[pos:pos + 1].isspace() and datos[pos:pos + 1] != b'#':
            pos += 1
        return datos[ini:pos]

    if token() != b'P5':
        raise ValueError('%s: no es un PGM P5' % ruta)
    ancho, alto, maxval = int(token()), int(token()), int(token())
    if maxval > 255 or maxval < 1:
        raise ValueError('%s: solo se admite maxval <= 255' % ruta)
    pos += 1  # un unico separador tras maxval
    if n_dat - pos < ancho * alto:
        raise ValueError('%s: datos PGM incompletos' % ruta)
    img = np.frombuffer(datos, dtype=np.uint8, count=ancho * alto, offset=pos)
    img = img.reshape(alto, ancho)
    if maxval != 255:
        img = np.minimum(255, (img.astype(np.float64) * 255.0 / maxval)).astype(np.uint8)
    return img


def _inundar(libre, fila0, col0):
    """Relleno por inundacion (4-vecinos) de la mascara `libre` desde una celda."""
    if not (0 <= fila0 < libre.shape[0] and 0 <= col0 < libre.shape[1]) or not libre[fila0, col0]:
        raise ValueError('la pose de inicio no esta en suelo libre')
    alcanzado = np.zeros_like(libre)
    alcanzado[fila0, col0] = True
    while True:
        nuevo = alcanzado.copy()
        nuevo[1:, :] |= alcanzado[:-1, :]
        nuevo[:-1, :] |= alcanzado[1:, :]
        nuevo[:, 1:] |= alcanzado[:, :-1]
        nuevo[:, :-1] |= alcanzado[:, 1:]
        nuevo &= libre
        if np.array_equal(nuevo, alcanzado):
            return alcanzado
        alcanzado = nuevo


# ---------------------------------------------------------------------------
# Mundo
# ---------------------------------------------------------------------------
class Mundo:
    """Mundo 2D: tipo 'segmentos' (paredes + muebles) o 'mapa' (rejilla)."""

    def __init__(self, tipo, inicio, segmentos=None, rectangulos=None,
                 bloq=None, res_mapa=None, origen_mapa=None):
        self.tipo = tipo
        self.inicio = (float(inicio[0]), float(inicio[1]), math.radians(float(inicio[2])))
        self._cache_verdad = {}
        if tipo == 'segmentos':
            segs = [tuple(map(float, s)) for s in (segmentos or [])]
            rects = []
            for r in (rectangulos or []):
                x0, y0, x1, y1 = map(float, r)
                x0, x1 = min(x0, x1), max(x0, x1)
                y0, y1 = min(y0, y1), max(y0, y1)
                rects.append((x0, y0, x1, y1))
                segs += rect_a_segmentos(x0, y0, x1, y1)
            if not segs:
                raise ValueError('mundo sin segmentos')
            self.segs = np.array(segs, dtype=float)
            self.rects = np.array(rects, dtype=float).reshape(-1, 4)
            self._p = self.segs[:, :2]
            self._e = self.segs[:, 2:] - self._p
            self._l2 = np.maximum((self._e ** 2).sum(axis=1), 1e-12)
            self.bbox = (min(self.segs[:, 0].min(), self.segs[:, 2].min()),
                         min(self.segs[:, 1].min(), self.segs[:, 3].min()),
                         max(self.segs[:, 0].max(), self.segs[:, 2].max()),
                         max(self.segs[:, 1].max(), self.segs[:, 3].max()))
        elif tipo == 'mapa':
            self.bloq = np.ascontiguousarray(bloq, dtype=bool)   # [filas (y creciente), cols]
            self.res_mapa = float(res_mapa)
            self.origen_mapa = (float(origen_mapa[0]), float(origen_mapa[1]))
            alto, ancho = self.bloq.shape
            self.bbox = (self.origen_mapa[0], self.origen_mapa[1],
                         self.origen_mapa[0] + ancho * self.res_mapa,
                         self.origen_mapa[1] + alto * self.res_mapa)
        else:
            raise ValueError("tipo de mundo desconocido: %r" % (tipo,))

    # -- carga --------------------------------------------------------------
    @classmethod
    def desde_yaml(cls, ruta):
        import yaml
        with open(ruta, 'r', encoding='utf-8') as f:
            d = yaml.safe_load(f)
        return cls.desde_dict(d, os.path.dirname(os.path.abspath(ruta)))

    @classmethod
    def desde_dict(cls, d, base_dir='.'):
        tipo = d.get('tipo', 'segmentos')
        inicio = d.get('inicio', [0.0, 0.0, 0.0])
        if tipo == 'segmentos':
            return cls('segmentos', inicio, d.get('segmentos'), d.get('rectangulos'))
        if tipo == 'mapa':
            import yaml
            ruta_mapa = os.path.join(base_dir, d['mapa'])
            with open(ruta_mapa, 'r', encoding='utf-8') as f:
                m = yaml.safe_load(f)
            img = leer_pgm(os.path.join(os.path.dirname(os.path.abspath(ruta_mapa)), m['image']))
            negate = int(m.get('negate', 0))
            v = img.astype(np.float64)
            p = (v / 255.0) if negate else ((255.0 - v) / 255.0)
            free = float(m.get('free_thresh', 0.25))
            # Ocupado (p >= occupied) y desconocido (entre umbrales) bloquean.
            bloq = (p >= free)[::-1]            # fila 0 = y minima
            org = m.get('origin', [0.0, 0.0, 0.0])
            return cls('mapa', inicio, bloq=bloq, res_mapa=float(m['resolution']),
                       origen_mapa=(org[0], org[1]))
        raise ValueError("tipo de mundo desconocido: %r" % (tipo,))

    # -- trazado de rayos ---------------------------------------------------
    def trazar(self, x, y, th, n_rayos=400, rango_max=10.0):
        if self.tipo == 'segmentos':
            return self._trazar_segmentos(x, y, th, n_rayos, rango_max)
        return self._trazar_mapa(x, y, th, n_rayos, rango_max)

    def _trazar_segmentos(self, x, y, th, n, rango_max):
        ang = th + np.arange(n) * (2.0 * math.pi / n)
        d = np.stack([np.cos(ang), np.sin(ang)], axis=1)               # (R, 2)
        p, e = self._p, self._e
        w = p - np.array([x, y])                                        # (S, 2)
        den = d[:, None, 0] * e[None, :, 1] - d[:, None, 1] * e[None, :, 0]
        with np.errstate(divide='ignore', invalid='ignore'):
            t = (w[None, :, 0] * e[None, :, 1] - w[None, :, 1] * e[None, :, 0]) / den
            u = (w[None, :, 0] * d[:, None, 1] - w[None, :, 1] * d[:, None, 0]) / den
        ok = (np.abs(den) > 1e-12) & (t > 1e-6) & (u >= 0) & (u <= 1)
        t = np.where(ok, t, np.inf).min(axis=1)
        t[t > rango_max] = np.inf
        return t

    def _trazar_mapa(self, x, y, th, n, rango_max):
        res = self.res_mapa
        paso = res * 0.5
        k = int(rango_max / paso)
        t = (np.arange(1, k + 1, dtype=np.float32) * np.float32(paso))   # (K,)
        ang = (th + np.arange(n) * (2.0 * math.pi / n)).astype(np.float32)
        cx = np.float32(x - self.origen_mapa[0]) + np.cos(ang)[:, None] * t[None, :]
        cy = np.float32(y - self.origen_mapa[1]) + np.sin(ang)[:, None] * t[None, :]
        inv = np.float32(1.0 / res)
        ix = np.floor(cx * inv).astype(np.int32)
        iy = np.floor(cy * inv).astype(np.int32)
        alto, ancho = self.bloq.shape
        fuera = (ix < 0) | (ix >= ancho) | (iy < 0) | (iy >= alto)
        np.clip(ix, 0, ancho - 1, out=ix)
        np.clip(iy, 0, alto - 1, out=iy)
        golpe = self.bloq[iy, ix] | fuera                               # (R, K)
        primero = golpe.argmax(axis=1)
        hay = golpe[np.arange(n), primero]
        dist = t[primero].astype(np.float64)
        dist[~hay] = np.inf
        return dist

    # -- colisiones ---------------------------------------------------------
    def choca(self, x, y, radio):
        if self.tipo == 'segmentos':
            b = self.bbox
            if x < b[0] or x > b[2] or y < b[1] or y > b[3]:
                return True                                             # fuera del mundo
            if len(self.rects):
                r = self.rects
                if np.any((x > r[:, 0]) & (x < r[:, 2]) & (y > r[:, 1]) & (y < r[:, 3])):
                    return True                                         # dentro de un mueble
            q = np.array([x, y])
            u = np.clip(((q - self._p) * self._e).sum(axis=1) / self._l2, 0.0, 1.0)
            c = self._p + u[:, None] * self._e
            dist = np.hypot(c[:, 0] - x, c[:, 1] - y)
            return bool(np.any(dist < radio))
        # mapa: alguna celda bloqueada (ocupada/desconocida/fuera) dentro del disco
        res = self.res_mapa
        ox, oy = self.origen_mapa
        alto, ancho = self.bloq.shape
        j0 = int(math.floor((x - radio - ox) / res))
        j1 = int(math.floor((x + radio - ox) / res))
        i0 = int(math.floor((y - radio - oy) / res))
        i1 = int(math.floor((y + radio - oy) / res))
        if j0 < 0 or i0 < 0 or j1 >= ancho or i1 >= alto:
            return True
        sub = self.bloq[i0:i1 + 1, j0:j1 + 1]
        if not sub.any():
            return False
        cx = ox + (np.arange(j0, j1 + 1) + 0.5) * res
        cy = oy + (np.arange(i0, i1 + 1) + 0.5) * res
        dx = np.maximum(np.abs(cx - x) - res * 0.5, 0.0)
        dy = np.maximum(np.abs(cy - y) - res * 0.5, 0.0)
        toca = np.hypot(dx[None, :], dy[:, None]) < radio
        return bool(np.any(sub & toca))

    # -- verdad de suelo ----------------------------------------------------
    def _libre_en(self, xs, ys, res):
        """Mascara de 'suelo libre' (antes de inundar) para una malla de centros."""
        if self.tipo == 'segmentos':
            libre = np.ones((len(ys), len(xs)), dtype=bool)
            umbral = res * 0.75
            p, e, l2 = self._p, self._e, self._l2
            for i, y in enumerate(ys):
                # distancia de cada centro de la fila a todos los segmentos
                qx = xs[:, None] - p[None, :, 0]
                qy = y - p[None, :, 1]
                u = np.clip((qx * e[None, :, 0] + qy * e[None, :, 1]) / l2[None, :], 0.0, 1.0)
                ddx = qx - u * e[None, :, 0]
                ddy = qy - u * e[None, :, 1]
                libre[i] = (ddx * ddx + ddy * ddy).min(axis=1) >= umbral * umbral
            return libre
        ox, oy = self.origen_mapa
        alto, ancho = self.bloq.shape
        jx = np.floor((xs - ox) / self.res_mapa).astype(int)
        iy = np.floor((ys - oy) / self.res_mapa).astype(int)
        dentro = ((jx >= 0) & (jx < ancho))[None, :] & ((iy >= 0) & (iy < alto))[:, None]
        jc = np.clip(jx, 0, ancho - 1)
        ic = np.clip(iy, 0, alto - 1)
        return dentro & ~self.bloq[np.ix_(ic, jc)]

    def rejilla_verdad(self, res=0.05):
        """Suelo alcanzable desde `inicio`: (libre bool [filas, cols], (ox, oy)).

        (ox, oy) es la esquina inferior izquierda de la celda [0, 0]; fila = y.
        """
        clave = round(float(res), 6)
        if clave in self._cache_verdad:
            return self._cache_verdad[clave]
        b = self.bbox
        ox, oy = b[0] - res, b[1] - res
        cols = int(math.ceil((b[2] - b[0]) / res)) + 3
        filas = int(math.ceil((b[3] - b[1]) / res)) + 3
        xs = ox + (np.arange(cols) + 0.5) * res
        ys = oy + (np.arange(filas) + 0.5) * res
        libre = self._libre_en(xs, ys, res)
        if self.tipo == 'segmentos' and len(self.rects):
            for r in self.rects:
                dentro_x = (xs > r[0]) & (xs < r[2])
                dentro_y = (ys > r[1]) & (ys < r[3])
                libre &= ~(dentro_y[:, None] & dentro_x[None, :])
        j0 = int(math.floor((self.inicio[0] - ox) / res))
        i0 = int(math.floor((self.inicio[1] - oy) / res))
        alcanzable = _inundar(libre, i0, j0)
        self._cache_verdad[clave] = (alcanzable, (ox, oy))
        return self._cache_verdad[clave]

    def area_libre(self, res=0.05):
        libre, _ = self.rejilla_verdad(res)
        return float(libre.sum()) * res * res

    def cobertura(self, mapa_data, ancho, alto, res, origen_x, origen_y, pose_inicio,
                  res_verdad=0.05):
        """Fraccion del suelo verdadero visto como libre (0..25) en el OccupancyGrid.

        El marco `map` del SLAM coincide con la pose de inicio del robot.
        """
        libre, (ox, oy) = self.rejilla_verdad(res_verdad)
        ii, jj = np.nonzero(libre)
        total = int(ii.size)
        if total == 0:
            return {'libre_total': 0, 'libre_visto': 0, 'porcentaje': 0.0}
        wx = ox + (jj + 0.5) * res_verdad
        wy = oy + (ii + 0.5) * res_verdad
        x0, y0, yaw0 = pose_inicio
        c, s = math.cos(yaw0), math.sin(yaw0)
        dx, dy = wx - x0, wy - y0
        mx = c * dx + s * dy
        my = -s * dx + c * dy
        jm = np.floor((mx - origen_x) / res).astype(int)
        im = np.floor((my - origen_y) / res).astype(int)
        dentro = (jm >= 0) & (jm < ancho) & (im >= 0) & (im < alto)
        datos = np.asarray(mapa_data, dtype=np.int16).reshape(alto, ancho)
        val = datos[np.clip(im, 0, alto - 1), np.clip(jm, 0, ancho - 1)]
        visto = dentro & (val >= 0) & (val <= 25)
        n_visto = int(visto.sum())
        return {'libre_total': total, 'libre_visto': n_visto,
                'porcentaje': 100.0 * n_visto / total}


# ---------------------------------------------------------------------------
# Base diferencial
# ---------------------------------------------------------------------------
class BaseDiferencial:
    """Limites de velocidad, rampas de aceleracion y timeout de la consigna."""

    def __init__(self, max_v=0.25, max_w=1.5, acc_v=0.5, acc_w=2.0, timeout=0.5):
        self.max_v, self.max_w = float(max_v), float(max_w)
        self.acc_v, self.acc_w = float(acc_v), float(acc_w)
        self.timeout = float(timeout)
        self.v_cmd = 0.0
        self.w_cmd = 0.0
        self.t_orden = -math.inf
        self.v = 0.0
        self.w = 0.0

    def orden(self, v, w, t):
        self.v_cmd = max(-self.max_v, min(self.max_v, float(v)))
        self.w_cmd = max(-self.max_w, min(self.max_w, float(w)))
        self.t_orden = float(t)

    @staticmethod
    def _hacia(actual, objetivo, max_delta):
        d = objetivo - actual
        if d > max_delta:
            return actual + max_delta
        if d < -max_delta:
            return actual - max_delta
        return objetivo

    def paso(self, dt, t):
        if t - self.t_orden > self.timeout:
            obj_v, obj_w = 0.0, 0.0
        else:
            obj_v, obj_w = self.v_cmd, self.w_cmd
        self.v = self._hacia(self.v, obj_v, self.acc_v * dt)
        self.w = self._hacia(self.w, obj_w, self.acc_w * dt)
        return self.v, self.w

    def parar(self):
        """Anula las velocidades reales (p. ej. tras un choque)."""
        self.v = 0.0
        self.w = 0.0


def integrar(x, y, th, v, w, dt):
    """Integracion exacta de arco de un robot diferencial -> (x, y, th)."""
    if abs(w * dt) < 1e-9:
        return (x + v * dt * math.cos(th + 0.5 * w * dt),
                y + v * dt * math.sin(th + 0.5 * w * dt),
                envolver(th + w * dt))
    th2 = th + w * dt
    r = v / w
    return (x + r * (math.sin(th2) - math.sin(th)),
            y - r * (math.cos(th2) - math.cos(th)),
            envolver(th2))


def cobertura(mundo, *args, **kwargs):
    """Atajo: cobertura(mundo, mapa_data, ancho, alto, res, ox, oy, pose_inicio)."""
    return mundo.cobertura(*args, **kwargs)
