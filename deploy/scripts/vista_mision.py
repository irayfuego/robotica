"""Vista en vivo de una misión simulada: mapa (PNG) y estado del explorador.

El proceso de la misión (mision_sim, que ya está suscrito al explorador durante
todo el recorrido) escribe un JSON pequeño cada pocos segundos; el panel solo lo
lee. Así el panel no arranca procesos ni participantes de DDS por cada consulta.

Sin dependencias de ROS: se puede probar en cualquier máquina.
"""
import json
import os
import struct
import time
import zlib

PERIODO_PNG_S = 5.0     # como mucho un PNG nuevo cada 5 s (el SLAM publica más a menudo)
CADUCIDAD_S = 25.0      # vista o mapa más viejos que esto no se muestran


def png(width, height, cells):
    """PNG en escala de grises de un OccupancyGrid (desconocido gris, libre blanco)."""
    if not (0 < width <= 2048 and 0 < height <= 2048 and len(cells) == width * height):
        raise ValueError("dimensiones inválidas")

    def chunk(tag, data):
        return (struct.pack(">I", len(data)) + tag + data
                + struct.pack(">I", zlib.crc32(tag + data) & 0xffffffff))
    raw = bytearray()
    for y in range(height - 1, -1, -1):
        raw.append(0)
        raw.extend(205 if v < 0 else 255 - round(min(100, v) * 2.55)
                   for v in cells[y * width:(y + 1) * width])
    return (b"\x89PNG\r\n\x1a\n"
            + chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 0, 0, 0, 0))
            + chunk(b"IDAT", zlib.compress(bytes(raw))) + chunk(b"IEND", b""))


class EscritorVista:
    """Lo usa el proceso de la misión. No publica nada en ROS."""

    def __init__(self, ruta, inicio, periodo_png_s=PERIODO_PNG_S, reloj=time.time):
        self.ruta = str(ruta)
        self.inicio = float(inicio)
        self.periodo_png_s = periodo_png_s
        self.reloj = reloj
        self._png_hex = None
        self._mapa_t = None
        self._t_png = float("-inf")

    def mapa(self, width, height, cells, sello):
        """Guarda el mapa si es de esta misión y ha pasado el periodo. Devuelve True si lo usa."""
        ahora = self.reloj()
        if sello < self.inicio - 1.0 or sello > ahora + 1.0:
            return False        # mapa retenido de otra misión o sello imposible
        if ahora - self._t_png < self.periodo_png_s:
            return False
        try:
            self._png_hex = png(width, height, cells).hex()
        except ValueError:
            return False
        self._mapa_t = float(sello)
        self._t_png = ahora
        return True

    def escribir(self, explorador):
        datos = {"t": self.reloj(), "mapa_t": self._mapa_t, "png": self._png_hex,
                 "explorador": explorador if isinstance(explorador, dict) else None}
        tmp = self.ruta + ".tmp"
        with open(tmp, "w", encoding="utf-8", newline="\n") as f:
            json.dump(datos, f, separators=(",", ":"))
        os.replace(tmp, self.ruta)


def leer(ruta, ahora=None, caducidad_s=CADUCIDAD_S):
    """Lo usa el panel: {'png': hex, 'explorador': dict} con lo que esté vigente."""
    ahora = time.time() if ahora is None else ahora
    try:
        with open(ruta, encoding="utf-8") as f:
            d = json.load(f)
    except (OSError, ValueError):
        return {}
    if not isinstance(d, dict):
        return {}
    t = d.get("t")
    if not isinstance(t, (int, float)) or ahora - t >= caducidad_s:
        return {}
    datos = {}
    if isinstance(d.get("explorador"), dict):
        datos["explorador"] = d["explorador"]
    mapa_t = d.get("mapa_t")
    if (isinstance(d.get("png"), str) and isinstance(mapa_t, (int, float))
            and ahora - mapa_t < caducidad_s):
        datos["png"] = d["png"]
    return datos
