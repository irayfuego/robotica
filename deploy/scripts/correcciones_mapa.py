"""F2b: propuesta de candidato en memoria. Nunca guarda ni activa mapas."""
import math
import numpy as np
import comparar_mapas as f2


def candidato(base, editado, nuevo, umbrales=None):
    """Devuelve candidato y auditoría. Los tres mapas deben usar igual resolución."""
    u = umbrales or f2.Umbrales()
    if (base.ocupado.shape != editado.ocupado.shape
            or base.origen != editado.origen or base.res != editado.res):
        raise ValueError("La edición debe conservar la geometría de referencia")
    for m in (base, editado, nuevo):
        if not math.isfinite(m.res) or m.res <= 0:
            raise ValueError("Resolución inválida")
        if m.ocupado.shape != m.libre.shape or np.any(m.ocupado & m.libre):
            raise ValueError("Estados de celda inválidos")
    resultado = f2.comparar(base, nuevo, u)
    if resultado["veredicto"] == f2.NO_COMPARABLE:
        raise ValueError("Mapas no comparables")
    d = resultado["metricas"]["desplazamiento"]
    if d["puntos"] < 10 or d["coincidentes_mejor"] < 0.8:
        raise ValueError("Registro rígido insuficiente")
    # Mismo centro y sentido que la búsqueda de F2, en la rejilla unión.
    g = f2._alinear(base, nuevo)
    yy, xx = np.nonzero((g["occ_r"] | g["lib_r"]) & (g["occ_n"] | g["lib_n"]))
    if not len(xx):
        raise ValueError("Sin zona común")
    cx = g["gx0"] + (float(xx.mean()) + .5) * base.res
    cy = g["gy0"] + (float(yy.mean()) + .5) * base.res
    a = math.radians(d["grados"])
    c, s = math.cos(a), math.sin(a)
    estado_base = base.ocupado.astype(int) - base.libre.astype(int)
    estado_edit = editado.ocupado.astype(int) - editado.libre.astype(int)
    filas, cols = np.nonzero(estado_base != estado_edit)
    occ, lib = nuevo.ocupado.copy(), nuevo.libre.copy()
    cambios, usados = [], set()
    for r, k in zip(filas, cols):
        valor = int(estado_edit[r, k])
        if valor == 0:
            raise ValueError("Una edición debe pintar u ofrecer libre explícitamente")
        x = base.origen[0] + (k + .5) * base.res - cx - d["dx_m"]
        y = base.origen[1] + (r + .5) * base.res - cy - d["dy_m"]
        # Inversa de la transformación de nuevo a referencia.
        j = math.floor((cx + c*x + s*y - nuevo.origen[0]) / nuevo.res)
        i = math.floor((cy - s*x + c*y - nuevo.origen[1]) / nuevo.res)
        if not (0 <= i < occ.shape[0] and 0 <= j < occ.shape[1]):
            raise ValueError("Edición fuera del mapa candidato")
        if (i, j) in usados:
            raise ValueError("Varias ediciones caen en la misma celda")
        usados.add((i, j))
        cambios.append({"referencia": [int(r), int(k)], "candidato": [i, j],
                        "antes": int(occ[i,j])-int(lib[i,j]), "despues": valor})
        occ[i,j], lib[i,j] = valor == 1, valor == -1
    return (f2.MapaCuadricula(occ, lib, nuevo.res, nuevo.origen),
            {"registro": d, "centro": [cx, cy], "veredicto_f2": resultado["veredicto"],
             "cambios": cambios})
