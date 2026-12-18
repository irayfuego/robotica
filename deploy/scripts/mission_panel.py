"""Control local de simulación para el panel. Nunca acepta rutas ni órdenes externas."""
import json
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import sys
import threading
import time

import vista_mision
from vista_mision import png  # noqa: F401  (se mantiene el nombre)

WS = Path("/home/mimavi/robotica_ws")
MUNDO = WS / "src/robotica_bringup/config/mundos/dos_habitaciones.yaml"
BASE = Path.home() / ".local/state/robot/sim-panel"
_proceso = None
_ruta = None
_lock = threading.Lock()
_inicio = 0.0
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
                    "--salida-launch", str(directorio / "launch.log"),
                    "--vista", str(directorio / "vista.json")]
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

def _vigente(ruta):
    return (habilitado() and ruta is not None and _ruta == ruta
            and _proceso is not None and _proceso.poll() is None
            and _estado().get("estado") in ("explorando", "volviendo"))


def muestra():
    """Lee la vista que escribe el propio proceso de la misión (vista.json)."""
    with _lock:
        ruta = _ruta
        if not _vigente(ruta):
            return {}
    return vista_mision.leer(ruta.parent / "vista.json", caducidad_s=_CADUCIDAD)
