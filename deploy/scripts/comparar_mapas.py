#!/usr/bin/env python3
"""Comparador de calidad de mapas (F2).

Compara un mapa NUEVO (p. ej. el que produce slam_toolbox al retomar el grafo
anterior) contra el mapa de REFERENCIA, ambos en el mismo marco de coordenadas,
y decide si el nuevo se puede usar para navegar: las paredes deben coincidir,
no puede haber paredes duplicadas ni el mapa desplazado/girado. Las zonas
nuevas (habitaciones que antes no se veian) estan permitidas.

Solo usa la biblioteca estandar + numpy (PIL es opcional, solo para --png).
No hay scipy en la Pi: las distancias se calculan con un chaflan iterativo.

Uso:
    python3 comparar_mapas.py REF.yaml NUEVO.yaml [--png diferencias.png] [--json]
Codigo de salida: 0 PASA, 1 FALLA, 2 NO_COMPARABLE o error.

API:
    cargar_mapa(ruta_yaml)            -> MapaCuadricula
    comparar(ref, nuevo, umbrales)    -> {"veredicto", "motivos", "metricas"}
    comparar_rutas(ref_yaml, nuevo_yaml, umbrales)
    generar_png(ref, nuevo, ruta_png, umbrales)
"""
import argparse
import json
import math
import os
import sys
from dataclasses import dataclass

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import map_versions as _mv  # noqa: E402

PASA = "PASA"
FALLA = "FALLA"
NO_COMPARABLE = "NO_COMPARABLE"


@dataclass
class Umbrales:
    """Todos los umbrales del comparador (distancias en metros)."""
    tol_pared_m: float = 0.10            # dos paredes coinciden si estan a <= esto
    min_zona_comun_m2: float = 2.0       # por debajo -> NO_COMPARABLE
    min_recuperadas: float = 0.85        # paredes de ref recuperadas en el nuevo
    min_confirmadas: float = 0.80        # paredes nuevas confirmadas por ref
    libre_cerca_m: float = 0.15          # ocupado en libre: ignorar si hay pared de ref a <= esto
    min_celdas_duplicado: int = 10       # tamano minimo de un conflicto para ser duplicado
    frac_duplicado: float = 0.70         # fraccion de celdas en la banda de duplicado
    dup_dist_min_m: float = 0.10         # banda de distancia a pared de ref (duplicado)
    dup_dist_max_m: float = 0.80
    min_largo_duplicado_m: float = 0.6   # una pared duplicada es alargada; una silla o una
                                         # mesilla junto a la pared (< 0,6 m) no cuenta
    desp_max_m: float = 0.30             # busqueda de desplazamiento: +-esto
    giro_max_grados: int = 3             # busqueda de giro: +-esto, pasos de 1 grado
    desp_max_mejora: float = 0.05        # mejora relativa tolerada del mejor movimiento
    desp_match_celdas: float = 1.5       # distancia (celdas) para contar una pared como coincidente
    max_puntos_desplazamiento: int = 3000
    max_duplicados_listados: int = 20


@dataclass
class MapaCuadricula:
    """Mapa trinario: fila 0 = y minima (imagen PGM volteada)."""
    ocupado: object
    libre: object
    res: float
    origen: tuple
    ruta: str = ""


# ----------------------------------------------------------------- carga

def cargar_mapa(ruta_yaml, desconocido_205=True):
    """Lee yaml+pgm (P5, 8 bits) y devuelve un MapaCuadricula.

    Semantica trinaria de map_server. Con desconocido_205=True (por defecto) el
    valor de pixel 205 (el que escribe map_saver para "desconocido") se trata
    siempre como desconocido aunque free_thresh sea 0,25 (p = 0,196 < 0,25 lo
    daria por libre)."""
    with open(ruta_yaml, "r", encoding="utf-8") as f:
        meta = _mv.parse_map_yaml(f.read())
    for clave in ("image", "resolution", "origin"):
        if clave not in meta:
            raise ValueError("el YAML no tiene '%s': %s" % (clave, ruta_yaml))
    res = meta["resolution"]
    if not isinstance(res, float) or res <= 0:
        raise ValueError("resolucion no valida en %s" % ruta_yaml)
    origen = meta["origin"]
    if not isinstance(origen, list) or len(origen) < 2 or \
            not all(isinstance(v, float) for v in origen[:2]):
        raise ValueError("origen no valido en %s" % ruta_yaml)
    negate = int(meta.get("negate", 0)) if isinstance(meta.get("negate", 0), float) else 0
    occ_t = float(meta.get("occupied_thresh", 0.65))
    free_t = float(meta.get("free_thresh", 0.25))
    img = str(meta["image"])
    if not os.path.isabs(img):
        img = os.path.join(os.path.dirname(os.path.abspath(ruta_yaml)), img)
    with open(img, "rb") as f:
        data = f.read()
    w, h, maxv, off = _mv.parse_pgm_header(data)
    if maxv > 255:
        raise ValueError("PGM de 16 bits no soportado: %s" % img)
    if len(data) - off < w * h:
        raise ValueError("PGM truncado: %s" % img)
    v = np.frombuffer(data, dtype=np.uint8, count=w * h, offset=off).reshape(h, w)
    v = v.astype(np.float32) / float(maxv)
    p = v if negate else (1.0 - v)
    ocupado = p > occ_t
    libre = p < free_t
    if desconocido_205 and maxv == 255 and not negate:
        libre &= (np.frombuffer(data, dtype=np.uint8, count=w * h, offset=off)
                  .reshape(h, w) != 205)
    ocupado = ocupado[::-1].copy()
    libre = libre[::-1].copy()
    return MapaCuadricula(ocupado, libre, float(res), (float(origen[0]), float(origen[1])),
                          ruta_yaml)


# ------------------------------------------------------------ utilidades

def _distancia(ocup, max_celdas):
    """Distancia (en celdas, chaflan 1 / 1.414) a la celda ocupada mas cercana.
    Valores > max_celdas quedan en inf."""
    d = np.full(ocup.shape, np.inf, dtype=np.float32)
    d[ocup] = 0.0
    if not ocup.any():
        return d
    dg = np.float32(1.4142135)
    uno = np.float32(1.0)
    for _ in range(int(math.ceil(max_celdas)) + 1):
        prev = d.copy()
        np.minimum(d[1:, :], d[:-1, :] + uno, out=d[1:, :])
        np.minimum(d[:-1, :], d[1:, :] + uno, out=d[:-1, :])
        np.minimum(d[:, 1:], d[:, :-1] + uno, out=d[:, 1:])
        np.minimum(d[:, :-1], d[:, 1:] + uno, out=d[:, :-1])
        np.minimum(d[1:, 1:], d[:-1, :-1] + dg, out=d[1:, 1:])
        np.minimum(d[:-1, :-1], d[1:, 1:] + dg, out=d[:-1, :-1])
        np.minimum(d[1:, :-1], d[:-1, 1:] + dg, out=d[1:, :-1])
        np.minimum(d[:-1, 1:], d[1:, :-1] + dg, out=d[:-1, 1:])
        if np.array_equal(prev, d):
            break
    d[d > max_celdas] = np.inf
    return d


def _componentes(mask):
    """Componentes conexas (8 vecinos) de una mascara. -> lista de arrays de indices planos."""
    h, w = mask.shape
    pendientes = set(np.flatnonzero(mask).tolist())
    desplaz = (1, -1, w, -w, w + 1, w - 1, -w + 1, -w - 1)
    comps = []
    while pendientes:
        ini = pendientes.pop()
        pila = [ini]
        comp = [ini]
        while pila:
            c = pila.pop()
            col = c % w
            for dsp in desplaz:
                n = c + dsp
                if n not in pendientes:
                    continue
                ncol = n % w
                if abs(ncol - col) > 1:      # no saltar de borde a borde
                    continue
                pendientes.discard(n)
                pila.append(n)
                comp.append(n)
        comps.append(np.array(comp, dtype=np.int64))
    return comps


def _alinear(ref, nuevo):
    """Coloca ambos mapas en la rejilla union. -> dict con arrays y origen comun."""
    res = ref.res
    gx0 = min(ref.origen[0], nuevo.origen[0])
    gy0 = min(ref.origen[1], nuevo.origen[1])
    offs = []
    for m in (ref, nuevo):
        ox = int(round((m.origen[0] - gx0) / res))
        oy = int(round((m.origen[1] - gy0) / res))
        offs.append((ox, oy))
    ancho = max(offs[0][0] + ref.ocupado.shape[1], offs[1][0] + nuevo.ocupado.shape[1])
    alto = max(offs[0][1] + ref.ocupado.shape[0], offs[1][1] + nuevo.ocupado.shape[0])
    out = []
    for m, (ox, oy) in zip((ref, nuevo), offs):
        h, w = m.ocupado.shape
        occ = np.zeros((alto, ancho), dtype=bool)
        lib = np.zeros((alto, ancho), dtype=bool)
        occ[oy:oy + h, ox:ox + w] = m.ocupado
        lib[oy:oy + h, ox:ox + w] = m.libre & ~m.ocupado
        out.append((occ, lib))
    return {"occ_r": out[0][0], "lib_r": out[0][1], "occ_n": out[1][0], "lib_n": out[1][1],
            "gx0": gx0, "gy0": gy0, "res": res}


def _desplazamiento(occ_n, known_r, cerca_ref, zona, res, u):
    """Busqueda exhaustiva pequena de (dx, dy, giro). Devuelve dict."""
    vacio = {"dx_m": 0.0, "dy_m": 0.0, "grados": 0.0, "mejora_relativa": 0.0,
             "puntos": 0, "coincidentes_identidad": 0.0, "coincidentes_mejor": 0.0}
    pts = np.argwhere(occ_n & known_r)
    if len(pts) == 0 or not zona.any():
        return vacio
    if len(pts) > u.max_puntos_desplazamiento:
        sel = np.linspace(0, len(pts) - 1, u.max_puntos_desplazamiento).astype(np.int64)
        pts = pts[sel]
    n = len(pts)
    h, w = cerca_ref.shape
    plano = cerca_ref.ravel()
    zr, zc = np.nonzero(zona)
    cy, cx = float(zr.mean()), float(zc.mean())
    py = pts[:, 0].astype(np.float64) - cy
    px = pts[:, 1].astype(np.float64) - cx
    rango = int(round(u.desp_max_m / res))

    def puntaje(ix, iy):
        ok = (ix >= 0) & (ix < w) & (iy >= 0) & (iy < h)
        idx = np.clip(iy, 0, h - 1) * w + np.clip(ix, 0, w - 1)
        return int(np.count_nonzero(plano[idx] & ok))

    ident = puntaje(np.rint(px + cx).astype(np.int64), np.rint(py + cy).astype(np.int64))
    mejor = (ident, 0, 0, 0)
    for g in range(-u.giro_max_grados, u.giro_max_grados + 1):
        a = math.radians(g)
        c, s = math.cos(a), math.sin(a)
        bx = np.rint(cx + c * px - s * py).astype(np.int64)
        by = np.rint(cy + s * px + c * py).astype(np.int64)
        for dy in range(-rango, rango + 1):
            for dx in range(-rango, rango + 1):
                if g == 0 and dx == 0 and dy == 0:
                    continue
                sc = puntaje(bx + dx, by + dy)
                if sc > mejor[0]:
                    mejor = (sc, dx, dy, g)
    sc, dx, dy, g = mejor
    mejora = (sc - ident) / float(max(ident, 1))
    return {"dx_m": dx * res, "dy_m": dy * res, "grados": float(g),
            "mejora_relativa": float(mejora), "puntos": int(n),
            "coincidentes_identidad": ident / float(n), "coincidentes_mejor": sc / float(n)}


def _fmt_coma(x, dec=2):
    return ("%.*f" % (dec, x)).replace(".", ",")


# -------------------------------------------------------------- analisis

def _analizar(ref, nuevo, u):
    """Devuelve (resultado, contexto). El contexto lo usa generar_png."""
    metricas = {}
    motivos = []
    if abs(ref.res - nuevo.res) > 1e-6:
        motivos.append("resoluciones distintas (%s y %s m/celda)"
                       % (_fmt_coma(ref.res, 3), _fmt_coma(nuevo.res, 3)))
        return {"veredicto": NO_COMPARABLE, "motivos": motivos, "metricas": metricas}, None
    g = _alinear(ref, nuevo)
    res = g["res"]
    occ_r, lib_r, occ_n, lib_n = g["occ_r"], g["lib_r"], g["occ_n"], g["lib_n"]
    known_r = occ_r | lib_r
    known_n = occ_n | lib_n
    zona = known_r & known_n
    zona_m2 = float(zona.sum()) * res * res
    metricas["zona_comun_m2"] = zona_m2
    metricas["resolucion_m"] = res
    if zona_m2 < u.min_zona_comun_m2:
        motivos.append("zona común demasiado pequeña: %s m² (mínimo %s m²)"
                       % (_fmt_coma(zona_m2), _fmt_coma(u.min_zona_comun_m2)))
        return {"veredicto": NO_COMPARABLE, "motivos": motivos, "metricas": metricas}, None

    tol_c = u.tol_pared_m / res + 1e-6
    k_ref = max(u.dup_dist_max_m, u.libre_cerca_m, u.tol_pared_m) / res + 2
    dt_r = _distancia(occ_r, k_ref)
    dt_n = _distancia(occ_n, tol_c + 2)

    # paredes de ref recuperadas / paredes nuevas confirmadas
    base_r = occ_r & known_n
    base_n = occ_n & known_r
    n_r, n_n = int(base_r.sum()), int(base_n.sum())
    recup = float((base_r & (dt_n <= tol_c)).sum()) / n_r if n_r else 1.0
    confi = float((base_n & (dt_r <= tol_c)).sum()) / n_n if n_n else 1.0
    metricas["paredes_ref_recuperadas"] = recup
    metricas["paredes_nuevas_confirmadas"] = confi
    metricas["celdas_pared_ref_comparadas"] = n_r
    metricas["celdas_pared_nuevas_comparadas"] = n_n

    # ocupado donde ref era libre (muebles, personas... o paredes duplicadas)
    conflicto = occ_n & lib_r & (dt_r > u.libre_cerca_m / res + 1e-6)
    metricas["ocupado_en_libre_m2"] = float(conflicto.sum()) * res * res

    duplicados = []
    ancho = conflicto.shape[1]
    for comp in _componentes(conflicto):
        if len(comp) < u.min_celdas_duplicado:
            continue
        filas, cols = comp // ancho, comp % ancho
        dist_m = dt_r[filas, cols] * res
        en_banda = (dist_m >= u.dup_dist_min_m - 1e-6) & (dist_m <= u.dup_dist_max_m + 1e-6)
        if float(en_banda.mean()) < u.frac_duplicado:
            continue
        if u.min_largo_duplicado_m > 0:
            ext = max(filas.max() - filas.min(), cols.max() - cols.min()) + 1
            if ext * res < u.min_largo_duplicado_m:
                continue
        duplicados.append({"x": float(g["gx0"] + (cols.mean() + 0.5) * res),
                           "y": float(g["gy0"] + (filas.mean() + 0.5) * res),
                           "celdas": int(len(comp))})
    duplicados.sort(key=lambda d: -d["celdas"])
    metricas["n_posibles_duplicados"] = len(duplicados)
    metricas["posibles_duplicados"] = duplicados[:u.max_duplicados_listados]

    # desplazamiento rigido
    cerca_ref = dt_r <= u.desp_match_celdas
    desp = _desplazamiento(occ_n, known_r, cerca_ref, zona, res, u)
    metricas["desplazamiento"] = desp

    # zona nueva (informativo)
    metricas["m2_nuevos"] = float((lib_n & ~known_r).sum()) * res * res

    # veredicto
    if recup < u.min_recuperadas:
        motivos.append("paredes que no coinciden: solo se recupera el %d %% de las anteriores (mínimo %d %%)"
                       % (round(recup * 100), round(u.min_recuperadas * 100)))
    if confi < u.min_confirmadas:
        motivos.append("paredes nuevas sin respaldo en el mapa anterior: solo %d %% confirmadas (mínimo %d %%)"
                       % (round(confi * 100), round(u.min_confirmadas * 100)))
    for d in duplicados[:u.max_duplicados_listados]:
        motivos.append("posible pared duplicada cerca de (%.1f, %.1f), %d celdas"
                       % (d["x"], d["y"], d["celdas"]))
    if len(duplicados) > u.max_duplicados_listados:
        motivos.append("y %d posibles duplicados más" % (len(duplicados) - u.max_duplicados_listados))
    movido = (desp["dx_m"] != 0 or desp["dy_m"] != 0 or desp["grados"] != 0)
    if movido and desp["mejora_relativa"] >= u.desp_max_mejora:
        mag = math.hypot(desp["dx_m"], desp["dy_m"])
        motivos.append("mapa desplazado %s m / %d° (el mejor encaje mejora un %d %%)"
                       % (_fmt_coma(mag), int(round(desp["grados"])),
                          round(desp["mejora_relativa"] * 100)))
    veredicto = FALLA if motivos else PASA
    ctx = {"g": g, "known_r": known_r, "known_n": known_n, "dt_r": dt_r, "dt_n": dt_n,
           "tol_c": tol_c, "conflicto": conflicto}
    return {"veredicto": veredicto, "motivos": motivos, "metricas": metricas}, ctx


def comparar(ref, nuevo, umbrales=None):
    """Compara dos MapaCuadricula. -> {'veredicto', 'motivos', 'metricas'}."""
    return _analizar(ref, nuevo, umbrales or Umbrales())[0]


def comparar_rutas(ref_yaml, nuevo_yaml, umbrales=None):
    return comparar(cargar_mapa(ref_yaml), cargar_mapa(nuevo_yaml), umbrales)


def generar_png(ref, nuevo, ruta_png, umbrales=None):
    """Imagen de diferencias (requiere PIL). Devuelve True si se escribio."""
    try:
        from PIL import Image
    except ImportError:
        return False
    u = umbrales or Umbrales()
    _, ctx = _analizar(ref, nuevo, u)
    if ctx is None:
        return False
    g = ctx["g"]
    occ_r, lib_r, occ_n, lib_n = g["occ_r"], g["lib_r"], g["occ_n"], g["lib_n"]
    tol_c = ctx["tol_c"]
    img = np.empty(occ_r.shape + (3,), dtype=np.uint8)
    img[:] = (150, 150, 150)                                   # desconocido
    img[lib_r | lib_n] = (255, 255, 255)                       # libre
    img[lib_n & ~ctx["known_r"]] = (120, 220, 120)             # zona nueva
    faltan = occ_r & ctx["known_n"] & ~(ctx["dt_n"] <= tol_c)
    img[faltan] = (40, 80, 255)                                # paredes de ref que faltan
    coinciden = occ_n & (ctx["dt_r"] <= tol_c)
    img[coinciden] = (0, 0, 0)                                 # coinciden
    conflicto = occ_n & ctx["known_r"] & ~(ctx["dt_r"] <= tol_c)
    img[conflicto] = (255, 0, 0)                               # nuevas en conflicto
    img[occ_n & ~ctx["known_r"]] = (0, 130, 0)                 # paredes en zona nueva
    Image.fromarray(img[::-1]).save(ruta_png)
    return True


# ------------------------------------------------------------------- CLI

def _imprimir(res):
    m = res["metricas"]
    print("Veredicto: %s" % res["veredicto"])
    for mot in res["motivos"]:
        print("  - %s" % mot)
    if not m:
        return
    print("Métricas:")
    if "zona_comun_m2" in m:
        print("  zona común: %s m²" % _fmt_coma(m["zona_comun_m2"]))
    if "paredes_ref_recuperadas" in m:
        print("  paredes anteriores recuperadas: %d %%" % round(m["paredes_ref_recuperadas"] * 100))
        print("  paredes nuevas confirmadas: %d %%" % round(m["paredes_nuevas_confirmadas"] * 100))
        print("  ocupado donde antes había libre: %s m²" % _fmt_coma(m["ocupado_en_libre_m2"]))
        print("  posibles duplicados: %d" % m["n_posibles_duplicados"])
        d = m["desplazamiento"]
        print("  mejor desplazamiento: dx=%s m dy=%s m giro=%d° (mejora %d %%)"
              % (_fmt_coma(d["dx_m"]), _fmt_coma(d["dy_m"]), int(round(d["grados"])),
                 round(d["mejora_relativa"] * 100)))
        print("  zona nueva: %s m²" % _fmt_coma(m["m2_nuevos"]))


def main(argv=None):
    try:
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    except Exception:
        pass
    ap = argparse.ArgumentParser(description="Compara la calidad de un mapa nuevo frente a uno de referencia.")
    ap.add_argument("ref")
    ap.add_argument("nuevo")
    ap.add_argument("--png", help="escribe una imagen de diferencias (requiere PIL)")
    ap.add_argument("--json", action="store_true", help="salida en JSON")
    args = ap.parse_args(argv)
    try:
        ref, nuevo = cargar_mapa(args.ref), cargar_mapa(args.nuevo)
        res = comparar(ref, nuevo)
    except (OSError, ValueError) as e:
        res = {"veredicto": NO_COMPARABLE, "motivos": ["error: %s" % e], "metricas": {}}
        ref = nuevo = None
    if args.json:
        print(json.dumps(res, ensure_ascii=False, indent=2))
    else:
        _imprimir(res)
    if args.png and ref is not None:
        if generar_png(ref, nuevo, args.png):
            if not args.json:
                print("Imagen: %s" % args.png)
        else:
            print("No se pudo generar la imagen (¿falta PIL o no hay zona común?)", file=sys.stderr)
    return {PASA: 0, FALLA: 1}.get(res["veredicto"], 2)


if __name__ == "__main__":
    sys.exit(main())
