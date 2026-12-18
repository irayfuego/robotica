"""Control local de simulación para el panel. Nunca acepta rutas ni órdenes externas."""
import json
import struct
import zlib
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import sys
import threading
import time

WS = Path("/home/mimavi/robotica_ws")
MUNDO = WS / "src/robotica_bringup/config/mundos/dos_habitaciones.yaml"
BASE = Path.home() / ".local/state/robot/sim-panel"
_proceso = None
_ruta = None
_lock = threading.Lock()
_inicio = 0.0
_cache = {}
_leyendo = False
_ultimo = float("-inf")
_INTERVALO = 15.0
_CADUCIDAD = 25.0


def habilitado():
    return (os.environ.get("ROBOT_MISION_SIM") == "1"
            and os.environ.get("ROS_DOMAIN_ID") == "77"
            and os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") == "LOCALHOST")


def _estado():
    try:
        if _ruta is None:
            raise FileNotFoundError()
        d = json.loads(_ruta.read_text(encoding="utf-8"))
        if not isinstance(d, dict) or not isinstance(d.get("progreso"), dict):
            raise ValueError()
        return d
    except (OSError, ValueError):
        return {"estado": "desconocido", "progreso": {}}


def estado():
    with _lock:
        vivo = _proceso is not None and _proceso.poll() is None
        d = _estado()
        d["en_curso"] = habilitado() and vivo
        d["puede_iniciar"] = habilitado() and not vivo
        d["puede_cancelar"] = (habilitado() and vivo
                               and d.get("estado") in ("preparando", "arrancando", "explorando", "volviendo"))
        return d


def iniciar():
    global _proceso, _ruta, _inicio
    with _lock:
        if not habilitado() or (_proceso is not None and _proceso.poll() is None) or not MUNDO.is_file():
            return False
        try:
            BASE.mkdir(parents=True, exist_ok=True)
            script = Path(__file__).with_name("mision.py")
            directorio = Path(tempfile.mkdtemp(prefix="ensayo-", dir=BASE))
            _ruta = directorio / "mision.json"
            argv = ["bash", "-c", 'source /opt/ros/jazzy/setup.bash && source "$1/install/setup.bash" && shift && exec "$@"',
                    "panel-sim", str(WS), sys.executable, str(script), "--sim", "--mundo", str(MUNDO),
                    "--dir-versiones", str(directorio / "versiones"), "--estado", str(_ruta),
                    "--salida-launch", str(directorio / "launch.log")]
            with (directorio / "mision.log").open("ab") as log:
                _inicio = time.time()
                _proceso = subprocess.Popen(argv, stdin=subprocess.DEVNULL,
                                            stdout=log, stderr=subprocess.STDOUT,
                                            start_new_session=True)
        except OSError:
            return False
        return True


def cancelar():
    with _lock:
        if (not habilitado() or _proceso is None or _proceso.poll() is not None
                or _estado().get("estado") not in ("preparando", "arrancando", "explorando", "volviendo")):
            return False
        try:
            _proceso.send_signal(signal.SIGINT)
            return True
        except ProcessLookupError:
            return False

def png(width, height, cells):
    if not (0 < width <= 2048 and 0 < height <= 2048 and len(cells) == width * height):
        raise ValueError("dimensiones inválidas")
    def chunk(tag, data):
        return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", zlib.crc32(tag + data) & 0xffffffff)
    raw = bytearray()
    for y in range(height - 1, -1, -1):
        raw.append(0)
        raw.extend(205 if v < 0 else 255 - round(min(100, v) * 2.55)
                   for v in cells[y * width:(y + 1) * width])
    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", width, height, 8, 0, 0, 0, 0))
            + chunk(b"IDAT", zlib.compress(bytes(raw))) + chunk(b"IEND", b""))



def muestra_ros(inicio):
    """Una muestra de mapa y explorador, sin publicar órdenes."""
    import rclpy
    from nav_msgs.msg import OccupancyGrid
    from std_msgs.msg import String
    from rclpy.qos import QoSProfile, DurabilityPolicy
    rclpy.init()
    n = rclpy.create_node("panel_mision_lectura")
    datos = {}
    def mapa_cb(m):
        sello = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if sello < max(inicio, time.time() - _CADUCIDAD) or sello > time.time() + 1:
            return
        try:
            datos["png"] = png(m.info.width, m.info.height, m.data).hex()
            datos["_mapa_t"] = sello
        except ValueError:
            pass
    def estado_cb(m):
        try:
            d = json.loads(m.data)
            if isinstance(d, dict):
                datos["explorador"] = d
        except ValueError:
            pass
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    n.create_subscription(OccupancyGrid, "/map", mapa_cb, qos)
    # No recuperar el último mensaje retenido de una misión anterior.
    n.create_subscription(String, "/explorador/estado", estado_cb, 1)
    try:
        limite = time.monotonic() + 3
        while time.monotonic() < limite and not ("png" in datos and "explorador" in datos):
            rclpy.spin_once(n, timeout_sec=0.1)
        print(json.dumps(datos))
    finally:
        n.destroy_node()
        rclpy.shutdown()


def _leer_ros(inicio):
    cmd = ["bash", "-c", 'source /opt/ros/jazzy/setup.bash && source "$1/install/setup.bash" && shift && exec "$@"',
           "panel-sim", str(WS), sys.executable, str(Path(__file__).resolve()), "leer", str(inicio)]
    r = subprocess.run(cmd, capture_output=True, text=True, timeout=8, check=True)
    d = json.loads(r.stdout)
    return d if isinstance(d, dict) else {}


def _vigente(ruta):
    return (habilitado() and ruta is not None and _ruta == ruta
            and _proceso is not None and _proceso.poll() is None
            and _estado().get("estado") in ("explorando", "volviendo"))


def _actualizar(ruta, inicio):
    global _leyendo, _cache
    datos = {}
    try:
        datos = _leer_ros(inicio)
    except (OSError, ValueError, subprocess.SubprocessError):
        pass
    finally:
        with _lock:
            if _vigente(ruta):
                _cache = {"ruta": ruta, "t": time.monotonic(), "datos": datos}
            _leyendo = False


def muestra():
    global _leyendo, _ultimo
    with _lock:
        ruta = _ruta
        if not _vigente(ruta):
            return {}
        ahora = time.monotonic()
        if not _leyendo and ahora - _ultimo >= _INTERVALO:
            _leyendo = True
            _ultimo = ahora
            threading.Thread(target=_actualizar, args=(ruta, _inicio), daemon=True).start()
        if _cache.get("ruta") == ruta and ahora - _cache["t"] < _CADUCIDAD:
            datos = dict(_cache["datos"])
            sello = datos.pop("_mapa_t", None)
            if sello is None or time.time() - sello >= _CADUCIDAD:
                datos.pop("png", None)
            return datos
        return {}


if __name__ == "__main__" and len(sys.argv) == 3 and sys.argv[1] == "leer" and habilitado():
    muestra_ros(float(sys.argv[2]))
