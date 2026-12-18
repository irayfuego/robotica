#!/usr/bin/env python3
"""Panel web de control del robot (puerto 8080) — v2.

Ademas de las acciones basicas (reset de mapa, cambio de modo, guardar mapa,
estado, log, parar), incorpora: ajustes de velocidad del mando, presets de
SLAM, gestion de mapas (elegir el activo para navegacion, ver, borrar),
mantenimiento (temperatura/tension, apagado seguro, reinicio, prueba de
motores, test del mando) y reinicio de los ojos.
Solo stdlib + PyYAML (presente por ROS). Servicio: robot-panel.service.
"""
import json
import os
import re
import struct
import mission_panel
import subprocess
import threading
import zlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse, parse_qs

from panel_diagnostics import Diagnostics

import map_versions  # guardado de mapas por versiones (misma carpeta que este script)

# Entorno ROS 2 (en el Pi). Va antes de importar/lanzar nada de ROS.
os.environ.setdefault("ROS_DOMAIN_ID", "0")
# Descubrimiento solo local con perfil Fast DDS (SHM + UDP en 127.0.0.1); ver deploy/config/fastdds_local.xml.
# ROS_AUTOMATIC_DISCOVERY_RANGE anularia el perfil (rmw añade sus transportes), asi que se quita.
if os.environ.get("ROBOT_MISION_SIM") != "1":
    os.environ.pop("ROS_AUTOMATIC_DISCOVERY_RANGE", None)
os.environ.setdefault("FASTRTPS_DEFAULT_PROFILES_FILE", "/home/mimavi/robotica_ws/deploy/config/fastdds_local.xml")
os.environ.setdefault("ROS_STATIC_PEERS", "127.0.0.1")  # unicast por loopback
os.environ.pop("ROS_LOCALHOST_ONLY", None)

WS = "/home/mimavi/robotica_ws"
TELEOP_YAML = WS + "/src/robotica_bringup/config/8bitdo_teleop.yaml"
SLAM_YAML = WS + "/src/robotica_bringup/config/slam_toolbox.yaml"
MODE_FILE = "/home/mimavi/robot_mode"
MAP_FILE = "/home/mimavi/robot_map"      # yaml del mapa activo para navegacion
LOG_FILE = "/tmp/robot_bringup.log"
MAPS_DIR = "/home/mimavi/maps"
MODES = {"mapping": "Mapeo", "navigation": "Navegación", "full": "Completo"}
EYES_YAML = WS + "/src/robot_eyes/config/robot_eyes_params.yaml"
LIDAR_REPOSO_FILE = "/home/mimavi/robot_lidar_reposo"   # segundos sin actividad antes de apagar el LIDAR
LIDAR_REPOSO_DEFECTO = 0     # desactivado: la pausa no ahorra bateria (el motor sigue girando)
LIDAR_REPOSO_VALORES = (0, 120, 300, 900, 1800)           # 0 = nunca apagar
EMOTIONS = ("neutral", "happy", "sad", "surprised", "angry", "confused", "suspicious")

_lock = threading.Lock()
_diagnostics = Diagnostics()


def sh(cmd, timeout=60):
    try:
        r = subprocess.run(["bash", "-c", cmd], capture_output=True,
                           text=True, timeout=timeout)
        return r.returncode, (r.stdout + r.stderr).strip()
    except subprocess.TimeoutExpired:
        return 124, "timeout tras %ss" % timeout


def rebuild_and_restart():
    """Recompila robotica_bringup (rapido, ~15s) y reinicia el bringup."""
    code, out = sh("cd %s && source /opt/ros/jazzy/setup.bash && "
                   "colcon build --symlink-install --packages-select robotica_bringup "
                   "2>&1 | tail -1 && sudo -n systemctl restart robot-bringup.service"
                   % WS, 150)
    return code, out + "\nServicio reiniciado: espera ~25s y reconecta Foxglove."


def get_mode():
    try:
        m = open(MODE_FILE).read().strip()
        return m if m in MODES else "mapping"
    except OSError:
        return "mapping"


def get_active_map():
    try:
        return open(MAP_FILE).read().strip()
    except OSError:
        return MAPS_DIR + "/casa.yaml"


def get_speeds():
    s = open(TELEOP_YAML, encoding="utf-8").read()
    def grab(block, key):
        m = re.search(block + r":\s*\n\s*" + key + r":\s*(-?[\d.]+)", s)
        return abs(float(m.group(1))) if m else None
    return {"v": grab("scale_linear", "x"), "vt": grab("scale_linear_turbo", "x"),
            "w": grab("scale_angular", "yaw"), "wt": grab("scale_angular_turbo", "yaw")}


def set_speeds(v, vt, w, wt):
    v, vt, w, wt = (round(float(x), 2) for x in (v, vt, w, wt))
    if not (0.05 <= v <= 1.0 and 0.05 <= vt <= 1.2):
        return 1, "velocidad lineal fuera de rango (0.05-1.0 / turbo 1.2)"
    if not (0.2 <= w <= 3.0 and 0.2 <= wt <= 3.5):
        return 1, "velocidad de giro fuera de rango (0.2-3.0 / turbo 3.5)"
    s = open(TELEOP_YAML, encoding="utf-8").read()
    # y lleva signo NEGATIVO (calibracion real del mando); x positivo
    def rep(block, pairs, txt):
        def f(m):
            out = m.group(1)
            for i, val in enumerate(pairs):
                out += m.group(2 + i * 2) + str(val)
            return out
        pat = "(" + block + r":)"
        for k, _ in pairs_keys:
            pat += r"(\s*\n\s*" + k + r":\s*)(-?[\d.]+)"
        return re.sub(pat, f, txt, count=1)
    for block, pairs_keys, pairs in (
            ("scale_linear", [("x", 0), ("y", 0)], [v, -v]),
            ("scale_linear_turbo", [("x", 0), ("y", 0)], [vt, -vt]),
            ("scale_angular", [("yaw", 0)], [w]),
            ("scale_angular_turbo", [("yaw", 0)], [wt])):
        s = rep(block, pairs, s)
    open(TELEOP_YAML, "w", encoding="utf-8").write(s)
    code, out = rebuild_and_restart()
    return code, ("Velocidades aplicadas: normal %.2f m/s | turbo %.2f m/s | "
                  "giro %.2f | giro turbo %.2f rad/s\n%s" % (v, vt, w, wt, out))


SLAM_PRESETS = {
    # (min_travel_dist, min_travel_head, correlation_window)
    "normal": (0.2, 0.2, 0.5),
    "parquet": (0.1, 0.15, 1.0),
}


def slam_preset(name):
    if name not in SLAM_PRESETS:
        return 1, "preset desconocido: %r" % name
    d, h, c = SLAM_PRESETS[name]
    s = open(SLAM_YAML, encoding="utf-8").read()
    s = re.sub(r"(minimum_travel_distance:\s*)[\d.]+", r"\g<1>%s" % d, s)
    s = re.sub(r"(minimum_travel_heading:\s*)[\d.]+", r"\g<1>%s" % h, s)
    s = re.sub(r"(correlation_search_space_dimension:\s*)[\d.]+", r"\g<1>%s" % c, s)
    open(SLAM_YAML, "w", encoding="utf-8").write(s)
    code, out = rebuild_and_restart()
    return code, ("Preset SLAM '%s' (scan cada %sm/%srad, ventana %sm). El mapa "
                  "se resetea con el reinicio.\n%s" % (name, d, h, c, out))


def maps_list():
    """Versiones (con estado/grafo) y mapas planos antiguos."""
    return map_versions.list_maps(MAPS_DIR, get_active_map())


def decode_throttled():
    _, t = sh("vcgencmd get_throttled 2>/dev/null | cut -d= -f2", 5)
    try:
        v = int(t, 16)
    except ValueError:
        return "?"
    now = "⚠️ BAJA TENSION AHORA" if v & 1 else "tension OK ahora"
    hist = " (hubo bajadas desde el arranque)" if v & 0x10000 else ""
    return now + hist


def status():
    _, active = sh("systemctl is-active robot-bringup.service", 10)
    _, load = sh("cut -d' ' -f1-3 /proc/loadavg", 5)
    _, joy = sh("test -e /dev/input/js0 && echo conectado || echo AUSENTE", 5)
    _, temp = sh("vcgencmd measure_temp 2>/dev/null | cut -d= -f2", 5)
    _, upt = sh("uptime -p", 5)
    sp = get_speeds()
    return {"servicio": active, "modo": MODES.get(get_mode(), "?"),
            "mapa_activo": os.path.basename(get_active_map()),
            "carga": load, "temperatura": temp, "alimentacion": decode_throttled(),
            "mando_js0": joy, "uptime": upt,
            "velocidades": "normal %.2f | turbo %.2f | giro %.2f | giro turbo %.2f"
                           % (sp["v"], sp["vt"], sp["w"], sp["wt"])}


def pgm_to_png(path, max_dim=900):
    """Convierte un PGM P5 (mapa de nav2) a PNG en gris, con submuestreo."""
    with open(path, "rb") as f:
        data = f.read()
    if not data.startswith(b"P5"):
        raise ValueError("no es PGM binario (P5)")
    # cabecera: P5, comentarios #, ancho alto, maxval
    pos, fields = 2, []
    while len(fields) < 3:
        while pos < len(data) and data[pos:pos + 1].isspace():
            pos += 1
        if data[pos:pos + 1] == b"#":
            while data[pos:pos + 1] not in (b"\n", b""):
                pos += 1
            continue
        start = pos
        while pos < len(data) and not data[pos:pos + 1].isspace():
            pos += 1
        fields.append(int(data[start:pos]))
    pos += 1  # el unico whitespace tras maxval
    w, h, _maxv = fields
    px = data[pos:pos + w * h]
    step = max(1, (max(w, h) + max_dim - 1) // max_dim)
    ow, oh = (w + step - 1) // step, (h + step - 1) // step
    raw = bytearray()
    for y in range(0, h, step):
        raw.append(0)  # filtro PNG: None
        row = px[y * w:(y + 1) * w]
        raw.extend(row[::step])
    def chunk(tag, payload):
        c = struct.pack(">I", len(payload)) + tag + payload
        return c + struct.pack(">I", zlib.crc32(tag + payload) & 0xffffffff)
    ihdr = struct.pack(">IIBBBBB", ow, oh, 8, 0, 0, 0, 0)  # gris 8 bits
    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", ihdr)
            + chunk(b"IDAT", zlib.compress(bytes(raw), 6)) + chunk(b"IEND", b""))


def panel_pub(*args, timeout=15):
    """Publica en un topic via el helper rclpy (~/panel_pub.py)."""
    import shlex
    q = " ".join(shlex.quote(a) for a in args)
    return sh("source /opt/ros/jazzy/setup.bash && "
              "timeout %d python3 /home/mimavi/panel_pub.py %s" % (timeout, q), timeout + 10)


def get_lidar_reposo():
    """Segundos de reposo del LIDAR guardados (0 = desactivado si falta el fichero o no es valido)."""
    try:
        txt = open(LIDAR_REPOSO_FILE).read().strip()
    except OSError:
        return LIDAR_REPOSO_DEFECTO
    if txt.isascii() and txt.isdigit() and len(txt) <= 4 and int(txt) <= 3600:
        return int(txt)
    return LIDAR_REPOSO_DEFECTO


def lidar_wake_raw(espera=5):
    """Despierta el LIDAR y espera hasta `espera` s a los barridos.

    Devuelve (codigo, {"suscriptores": int|None, "barridos": bool, "estado": str|None}, salida).
    """
    code, out = panel_pub("lidar_wake", str(espera), timeout=int(espera) + 12)
    m = re.search(r"(?m)^SUSCRIPTORES (\d+)", out)
    b = re.search(r"(?m)^BARRIDOS (si|no)", out)
    e = re.search(r"(?m)^ESTADO (\w+)", out)
    return code, {"suscriptores": int(m.group(1)) if m else None,
                  "barridos": bool(b and b.group(1) == "si"),
                  "estado": e.group(1) if e else None}, out


def despertar_lidar(espera=5):
    """Despierta el LIDAR antes de una accion que necesita barridos. Nunca falla ni bloquea
    mas de ~`espera`+unos segundos: si los barridos no llegan, la accion sigue igualmente."""
    try:
        return lidar_wake_raw(espera)[1]["barridos"]
    except Exception:  # noqa: BLE001
        return False


def lidar_wake():
    code, info, out = lidar_wake_raw(5)
    if info["suscriptores"] is None:
        return 1, "No se pudo despertar el LIDAR: %s" % (out or "sin respuesta del helper ROS")
    if not info["suscriptores"]:
        if info["barridos"]:
            return 0, ("El LIDAR ya está girando: la pausa (nodo lidar_reposo) no está activa "
                       "en este arranque.")
        return 1, ("No hay nodo lidar_reposo escuchando y no llegan barridos: el robot está "
                   "parado, arrancando o el LIDAR falla. Nada que despertar desde aquí.")
    if info["barridos"]:
        return 0, "LIDAR despierto: ya llegan barridos (estado: %s)." % (info["estado"] or "?")
    return map_versions.PENDIENTE, (
        "Petición de despertar enviada, pero aún no llegan barridos (estado: %s). "
        "Puede tardar unos segundos: mira el diagnóstico del LIDAR." % (info["estado"] or "?"))


def lidar_reposo_set(arg):
    """Guarda el plazo de reposo del LIDAR (s) y lo aplica en vivo si el nodo esta corriendo."""
    txt = str(arg).strip() if isinstance(arg, (str, int)) and not isinstance(arg, bool) else ""
    if not (txt.isascii() and txt.isdigit()) or int(txt) not in LIDAR_REPOSO_VALORES:
        return 1, "valor no permitido: %r (use uno de %s segundos; 0 = nunca apagar)" % (
            arg, ", ".join(str(v) for v in LIDAR_REPOSO_VALORES))
    segundos = int(txt)
    try:
        with open(LIDAR_REPOSO_FILE, "w") as f:
            f.write("%d\n" % segundos)
    except OSError as e:
        return 1, "no se pudo guardar el ajuste: %s" % e
    cuando = "nunca se pausa" if segundos == 0 else "pausa sus barridos tras %d s sin actividad" % segundos
    code, out = map_versions.make_ros_runner(WS)(
        map_versions._ros_query("param", "set", "/lidar_reposo", "idle_timeout_s", "%.1f" % segundos),
        20)
    if code == 0 and "ucce" in out.lower():   # "Set parameter successful"
        return 0, "LIDAR: %s. Aplicado en vivo y guardado para los próximos arranques." % cuando
    return map_versions.PARCIAL, (
        "LIDAR: %s. Ajuste guardado, pero el nodo lidar_reposo no está corriendo o no lo aceptó: "
        "se aplicará en el próximo arranque del robot. (%s)" % (cuando, out[-200:] or "sin salida"))


def tts_config(voice, speed):
    speed = int(speed)
    if not (80 <= speed <= 260):
        return 1, "velocidad TTS fuera de rango (80-260)"
    if not re.fullmatch(r"[a-z]{2}(-[a-z]{2,8})?", voice):
        return 1, "voz invalida (ej: es, es-la, en)"
    s = open(EYES_YAML, encoding="utf-8").read()
    s = re.sub(r'(tts_voice:\s*")[^"]*(")', r"\g<1>%s\g<2>" % voice, s, count=1)
    s = re.sub(r"(tts_speed:\s*)\d+", r"\g<1>%d" % speed, s, count=1)
    open(EYES_YAML, "w", encoding="utf-8").write(s)
    code, out = sh("sudo -n systemctl restart robot_eyes.service", 60)
    return code, "TTS: voz '%s', velocidad %d. Ojos reiniciados (tardan unos segundos).\n%s" % (voice, speed, out)


def do_action(action, arg):
    if action == "status":
        return 0, json.dumps(status(), ensure_ascii=False, indent=1)
    if action == "log":
        return sh("tail -30 %s" % LOG_FILE, 10)
    if action == "reset_map":
        return sh("sudo -n systemctl restart robot-bringup.service && "
                  "echo 'Reiniciado: mapa en blanco. Espera ~25s y reconecta Foxglove.'", 90)
    if action == "set_mode":
        if arg not in MODES:
            return 1, "modo invalido: %r" % arg
        open(MODE_FILE, "w").write(arg + "\n")
        code, out = sh("sudo -n systemctl restart robot-bringup.service", 90)
        return code, "Modo '%s' aplicado. Espera ~25s y reconecta Foxglove.\n%s" % (MODES[arg], out)
    if action == "save_map":
        label, note = arg or "", ""
        if label.startswith("{"):
            try:
                p = json.loads(label)
                label, note = p.get("label", ""), p.get("nota", "")
            except ValueError:
                return 1, "parametros de guardado invalidos"
        return map_versions.save_version(MAPS_DIR, label, note, map_versions.make_ros_runner(WS),
                                         mode=get_mode())
    if action == "resume_map":
        try:
            p = json.loads(arg)
            if not isinstance(p, dict):
                raise ValueError("Se esperaba un objeto.")
        except (TypeError, ValueError) as e:
            return 1, "Parámetros de reanudación inválidos: %s" % e
        # La reanudacion necesita barridos: despertar el LIDAR (si dormia) y esperar hasta 5 s.
        # Solo si la peticion va a prosperar (modo Mapeo y confirmada); si no llegan, sigue igual.
        if get_mode() == "mapping" and p.get("confirmacion") == p.get("name"):
            despertar_lidar(5)
        return map_versions.resume_version(
            MAPS_DIR, p.get("name"), p.get("inicio"), p.get("pose"), p.get("confirmacion"),
            map_versions.make_ros_runner(WS), mode=get_mode())
    if action == "lidar_wake":
        return lidar_wake()
    if action == "lidar_reposo_set":
        return lidar_reposo_set(arg)
    if action == "map_note":
        try:
            p = json.loads(arg)
            return map_versions.set_note(MAPS_DIR, p["name"], p.get("nota", ""))
        except (KeyError, ValueError) as e:
            return 1, "parametros de nota invalidos: %s" % e
    if action == "stop_robot":
        return sh("sudo -n systemctl stop robot-bringup.service && echo 'Robot PARADO.'", 60)
    if action == "set_speeds":
        try:
            p = json.loads(arg)
            return set_speeds(p["v"], p["vt"], p["w"], p["wt"])
        except (KeyError, ValueError) as e:
            return 1, "parametros de velocidad invalidos: %s" % e
    if action == "slam_preset":
        return slam_preset(arg)
    if action == "maps_list":
        return 0, json.dumps(maps_list(), ensure_ascii=False, indent=1)
    if action == "set_active_map":
        return map_versions.activate(MAPS_DIR, arg, MAP_FILE)
    if action == "delete_map":
        return map_versions.delete(MAPS_DIR, arg, get_active_map())
    if action == "motor_test":
        return sh("source /opt/ros/jazzy/setup.bash && source %s/install/setup.bash && "
                  "timeout 20 python3 /home/mimavi/motor_twitch.py" % WS, 30)
    if action == "joy_test":
        return sh("source /opt/ros/jazzy/setup.bash && "
                  "timeout 12 python3 /home/mimavi/joy_test.py" % (), 20)
    if action == "eyes_say":
        text = (arg or "").strip()[:200]
        if not text:
            return 1, "escribe algo que decir"
        code, out = panel_pub("say", text)
        return code, out or "Frase enviada: «%s»" % text
    if action == "eyes_emotion":
        if arg not in EMOTIONS:
            return 1, "emocion invalida: %r" % arg
        code, out = panel_pub("emotion", arg)
        return code, out or "Emoción '%s' enviada." % arg
    if action == "eyes_iris":
        m = re.fullmatch(r"#?([0-9a-fA-F]{6})", arg or "")
        if not m:
            return 1, "color invalido (usa #rrggbb)"
        r, g, b = (int(m.group(1)[i:i + 2], 16) / 255.0 for i in (0, 2, 4))
        code, out = panel_pub("iris", "%.3f" % r, "%.3f" % g, "%.3f" % b)
        return code, out or "Color de iris cambiado (en vivo, no persiste al reiniciar)."
    if action == "tts_config":
        try:
            p = json.loads(arg)
            return tts_config(p["voice"], p["speed"])
        except (KeyError, ValueError) as e:
            return 1, "parametros TTS invalidos: %s" % e
    if action == "restart_eyes":
        return sh("sudo -n systemctl restart robot_eyes.service && echo 'Ojos reiniciados.'", 60)
    if action == "stop_eyes":
        return sh("sudo -n systemctl stop robot_eyes.service && "
                  "echo 'Ojos y voz PARADOS: CPU libre para SLAM. Al acabar de mapear, usa Restaurar ojos.'", 60)
    if action == "reboot_pi":
        sh("sudo -n shutdown -r +0 'reinicio desde el panel' &", 5)
        return 0, "Reiniciando el Pi... vuelve a cargar esta pagina en ~1 minuto."
    if action == "shutdown_pi":
        sh("sudo -n shutdown -h +0 'apagado desde el panel' &", 5)
        return 0, "Apagando el Pi de forma SEGURA. Puedes cortar la corriente cuando el LED verde deje de parpadear."
    return 1, "accion desconocida: %r" % action


PAGE = """<!DOCTYPE html>
<html lang="es"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Robot — Panel de control</title>
<style>
 body{font-family:system-ui,sans-serif;background:#111;color:#eee;margin:0;padding:16px;max-width:640px;margin:auto}
 h1{font-size:1.3em}
 button{display:block;width:100%;margin:8px 0;padding:13px;font-size:1.02em;border:0;border-radius:10px;cursor:pointer;font-weight:600}
 .b-map{background:#2d6cdf;color:#fff}.b-nav{background:#7a3fd1;color:#fff}
 .b-reset{background:#e67e22;color:#fff}.b-save{background:#27ae60;color:#fff}
 .b-stop{background:#c0392b;color:#fff}.b-info{background:#333;color:#eee}
 .b-warn{background:#8e5b00;color:#fff}
 pre{background:#000;border:1px solid #333;border-radius:8px;padding:10px;white-space:pre-wrap;font-size:.85em;min-height:80px}
 input,select{width:100%;padding:9px;border-radius:8px;border:1px solid #444;background:#222;color:#eee;box-sizing:border-box;margin:4px 0}
 details{border:1px solid #333;border-radius:10px;padding:8px 12px;margin:10px 0;background:#1a1a1a}
 summary{cursor:pointer;font-weight:700;padding:6px 0;font-size:1.05em}
 .row{display:flex;gap:8px}.row>*{flex:1}
 label{font-size:.85em;color:#aaa}
 .busy{opacity:.5;pointer-events:none}
 img{max-width:100%;border-radius:8px;border:1px solid #333;margin-top:8px}
 small{color:#888}
</style></head><body>
<h1>🤖 Panel del robot</h1>
<div id="wrap">

<button class="b-reset" onclick="act('reset_map')">🔄 Resetear mapa (reinicia modo actual)</button>
<button class="b-info" onclick="act('status')">📊 Estado</button>

<details id="mission"><summary>Exploración</summary>
 <p id="mission-status" role="status">Sin datos de misión.</p>
 <p id="mission-progress"></p>
 <button class="b-map" id="mission-start" disabled onclick="startMission()">Explorar en simulación</button>
 <button class="b-stop" id="mission-cancel" disabled onclick="cancelMission()">Cancelar simulación</button>
 <img id="mission-map" hidden alt="Mapa en vivo">
</details>
<details id="diagnostics"><summary>Diagnóstico de solo lectura</summary>
 <p id="diag-status" role="status">Abra esta sección para ver la última muestra.</p>
 <dl id="diag-values" hidden>
  <dt>CPU y memoria</dt><dd id="diag-system"></dd>
  <dt>Micrófono</dt><dd id="diag-mic"></dd>
  <dt>Voz</dt><dd id="diag-voice"></dd>
  <dt>Ojos</dt><dd id="diag-eyes"></dd>
  <dt>LIDAR</dt><dd id="diag-lidar"></dd>
  <dt>Navegación</dt><dd id="diag-nav"></dd>
 </dl>
 <button class="b-info" onclick="act('lidar_wake')">⏰ Despertar LIDAR</button>
 <small>Actividad recibida por el panel. Las señales de ojos y voz son eventos ocasionales.</small>
</details>

<details><summary>⏸️ Pausa del LIDAR</summary>
 <label>Pausar los barridos del LIDAR tras estar sin actividad (mando, movimiento o metas de Nav2)</label>
 <select id="lidarreposo"></select>
 <button class="b-save" onclick="act('lidar_reposo_set',document.getElementById('lidarreposo').value)">Aplicar (en vivo, sin reiniciar)</button>
 <button class="b-info" onclick="act('lidar_wake')">⏰ Despertar LIDAR ahora</button>
 <small>No ahorra batería: el motor del LIDAR sigue girando (≈1,5 W). Solo libera algo de CPU de la Pi. Desactivado por defecto.</small>
</details>

<details open><summary>🚗 Modo del robot</summary>
 <button class="b-map" onclick="act('set_mode','mapping')">🗺️ MAPEO (SLAM + mando)</button>
 <button class="b-nav" onclick="act('set_mode','navigation')">🧭 NAVEGACIÓN (Nav2 + mapa activo)</button>
</details>

<details><summary>🎮 Velocidades del mando</summary>
 <div class="row"><div><label>Normal (m/s)</label><input id="v" value="0.40"></div>
 <div><label>Turbo (m/s)</label><input id="vt" value="0.80"></div></div>
 <div class="row"><div><label>Giro (rad/s)</label><input id="w" value="1.20"></div>
 <div><label>Giro turbo</label><input id="wt" value="2.00"></div></div>
 <button class="b-save" onclick="act('set_speeds',JSON.stringify({v:val('v'),vt:val('vt'),w:val('w'),wt:val('wt')}))">Aplicar velocidades (reinicia)</button>
 <small>Menos velocidad = menos patinaje = mejor mapa.</small>
</details>

<details><summary>🗺️ Ajuste de SLAM (presets)</summary>
 <button class="b-info" onclick="act('slam_preset','parquet')">🪵 Parquet resbaladizo (scans frecuentes + ventana ancha)</button>
 <button class="b-info" onclick="act('slam_preset','normal')">✳️ Normal (suelo con agarre)</button>
 <small>Cambiar el preset resetea el mapa.</small>
</details>

<details><summary>💾 Mapas</summary>
 <input id="mapname" placeholder="etiqueta de la versión (por defecto: casa)">
 <input id="mapnote" placeholder="nota opcional: zonas cubiertas (salón, pasillo…)">
 <button class="b-save" onclick="act('save_map',JSON.stringify({label:document.getElementById('mapname').value,nota:document.getElementById('mapnote').value}))">💾 Guardar nueva versión del mapa</button>
 <small>Cada guardado crea una versión nueva (nunca sobrescribe) con mapa de navegación + grafo de SLAM.</small>
 <button class="b-info" onclick="listMaps()">📃 Listar mapas</button>
 <div id="maps"></div>
 <div id="mapimg"></div>
</details>

<details><summary>👀 Ojos y voz</summary>
 <input id="saytext" placeholder="escribe algo y el robot lo dirá…">
 <button class="b-save" onclick="act('eyes_say',document.getElementById('saytext').value)">🗣️ Decir</button>
 <div class="row">
  <button class="b-info" style="margin:4px 0" onclick="act('eyes_emotion','happy')">😊</button>
  <button class="b-info" style="margin:4px 0" onclick="act('eyes_emotion','sad')">😢</button>
  <button class="b-info" style="margin:4px 0" onclick="act('eyes_emotion','surprised')">😮</button>
  <button class="b-info" style="margin:4px 0" onclick="act('eyes_emotion','angry')">😠</button>
  <button class="b-info" style="margin:4px 0" onclick="act('eyes_emotion','confused')">😕</button>
  <button class="b-info" style="margin:4px 0" onclick="act('eyes_emotion','suspicious')">🤨</button>
  <button class="b-info" style="margin:4px 0" onclick="act('eyes_emotion','neutral')">😐</button>
 </div>
 <div class="row" style="align-items:center">
  <label style="flex:2">Color de iris (en vivo)</label>
  <input type="color" id="iris" value="#3c78c8" style="height:42px;padding:2px">
  <button class="b-nav" style="margin:0" onclick="act('eyes_iris',document.getElementById('iris').value)">Aplicar</button>
 </div>
 <div class="row"><div><label>Voz TTS (es, es-la, en…)</label><input id="ttsv" value="es"></div>
 <div><label>Velocidad TTS (80-260)</label><input id="ttss" value="130"></div></div>
 <button class="b-save" onclick="act('tts_config',JSON.stringify({voice:document.getElementById('ttsv').value,speed:parseInt(document.getElementById('ttss').value)}))">Aplicar TTS (reinicia ojos)</button>
</details>

<details><summary>🔧 Mantenimiento</summary>
 <button class="b-info" onclick="act('joy_test')">🎮 Probar mando (pulsa botones al lanzarlo)</button>
 <button class="b-warn" onclick="if(confirm('El robot girará un poco sobre sí mismo. ¿Suelo despejado?'))act('motor_test')">⚙️ Probar motores (giro de 1s)</button>
 <button class="b-warn" onclick="act('stop_eyes')">🧘 Modo mapeo puro (parar ojos y voz → CPU para SLAM)</button>
 <button class="b-info" onclick="act('restart_eyes')">👀 Restaurar/reiniciar ojos</button>
 <button class="b-info" onclick="act('log')">📜 Log del robot</button>
 <button class="b-warn" onclick="if(confirm('¿Reiniciar la Raspberry?'))act('reboot_pi')">♻️ Reiniciar el Pi</button>
 <button class="b-stop" onclick="if(confirm('¿APAGAR la Raspberry de forma segura?'))act('shutdown_pi')">⏻ Apagar el Pi (seguro para la SSD)</button>
 <button class="b-stop" onclick="if(confirm('¿Parar TODO el robot?'))act('stop_robot')">⛔ Parar robot</button>
</details>

</div>
<pre id="out">Pulsa un botón…</pre>
<small>Foxglove: ws://192.168.1.233:8765 — tras reset/cambio de modo/velocidades, reconecta.</small>
<script>
const diagPanel=document.getElementById('diagnostics');
let diagLoading=false;
const unavailable='no disponible';
function diagText(id,text){document.getElementById('diag-'+id).textContent=text;}
function diagService(value){
 return {active:'activo',inactive:'inactivo',activating:'iniciando',deactivating:'deteniéndose',
         failed:'fallo',reloading:'recargando'}[value]||unavailable;
}
function diagNode(value){return value==null?unavailable:(value?'detectado':'no detectado');}
function diagTopic(value){
 if(!value)return unavailable;
 if(!value.publisher)return value.recent?'reciente; sin publicador actual':'sin publicador';
 return value.recent?'actividad reciente':'publicador sin actividad reciente';
}
function diagLidar(rest,scan){
 const scans=`Barridos /scan: ${diagTopic(scan)}`;
 if(rest==='en_reposo')return 'En pausa (sin barridos; el motor sigue girando): se reanuda al tocar el mando o con el botón Despertar';
 if(rest==='arrancando')return `arrancando… (${scans})`;
 if(rest==='parando')return `parando… (${scans})`;
 return scans;
}
const lidarOpciones={0:'Nunca pausar',120:'2 minutos',300:'5 minutos',900:'15 minutos',1800:'30 minutos'};
(function(){
 const sel=document.getElementById('lidarreposo'),actual=__LIDAR_REPOSO__;
 const valores=Object.keys(lidarOpciones).map(Number);
 if(!valores.includes(actual))valores.push(actual);
 valores.sort((x,y)=>x-y);
 sel.innerHTML=valores.map(v=>`<option value="${v}"${v===actual?' selected':''}>${lidarOpciones[v]||v+' s'}</option>`).join('');
})();
async function refreshDiagnostics(){
 if(!diagPanel.open||document.hidden||diagLoading)return;
 diagLoading=true;
 try{
  const response=await fetch('/diagnostico',{cache:'no-store'});
  if(!response.ok)throw new Error('HTTP');
  const {sample:d,age_seconds:age}=await response.json();
  document.getElementById('diag-values').hidden=!d;
  if(!d){diagText('status','Preparando la primera muestra…');return;}
  diagText('status',`Muestra de hace ${age} s`);
  const ram=d.memory?`${d.memory.available_mib} de ${d.memory.total_mib} MiB disponibles`:unavailable;
  diagText('system',`CPU ${d.cpu_percent==null?unavailable:d.cpu_percent+' %'} · memoria ${ram}`);
  const m=d.mic;
  diagText('mic',!m?unavailable:(!m.streams?'Sin captura ALSA registrada':
   `${m.streams} entrada(s) ALSA · ${m.running===true?'captura en curso':m.running===false?'sin captura en curso':'estado de captura no disponible'}`));
  const a=d.ros?.activity,n=d.ros?.nodes;
  diagText('voice',`Nodo ${diagNode(n?.voice)} · cambio de modo de voz: ${diagTopic(a?.voice)}`);
  diagText('eyes',`Servicio ${diagService(d.services['robot_eyes.service'])} · nodo ${diagNode(n?.eyes)} · animación: ${diagTopic(a?.eyes)}`);
  diagText('lidar',diagLidar(d.ros?.lidar_reposo,a?.scan));
  diagText('nav',`Base ${diagService(d.services['robot-bringup.service'])} · Nav2 ${diagNode(n?.nav)} · odometría: ${diagTopic(a?.odom)} · plan: ${diagTopic(a?.plan)}`);
 }catch(e){document.getElementById('diag-values').hidden=true;diagText('status','Diagnóstico no disponible.');}
 finally{diagLoading=false;}
}
diagPanel.addEventListener('toggle',refreshDiagnostics);
setInterval(refreshDiagnostics,5000);
const missionPanel=document.getElementById('mission');
let missionLoading=false;
async function refreshMission(){
 if(!missionPanel.open||missionLoading)return;
 missionLoading=true;
 const button=document.getElementById('mission-cancel');
 const map=document.getElementById('mission-map');
 try{
  const r=await fetch('/mission',{cache:'no-store'});
  if(!r.ok)throw Error('sin datos');
  const d=await r.json(), p=d.progreso||{};
  document.getElementById('mission-status').textContent=d.estado+' · '+(d.motivo||'')+' · Actualización: '+(d.t?new Date(d.t*1000).toLocaleTimeString():'—');
  document.getElementById('mission-progress').textContent=
   'Metas: '+(p.metas_ok??'—')+' · Tiempo: '+(p.tiempo_s??'—')+
   ' s · Batería: '+(d.bateria_v??'—')+' V · Fronteras: '+(p.fronteras_pendientes??'—');
  button.disabled=!d.puede_cancelar;
  document.getElementById('mission-start').disabled=!d.puede_iniciar;
  if(d.en_curso){
   const live=await (await fetch('/mission-live',{cache:'no-store'})).json();
   const e=live.explorador||{};
   document.getElementById('mission-progress').textContent=
    'Metas: '+(e.metas_ok??p.metas_ok??'—')+' · Tiempo: '+(e.tiempo_s??p.tiempo_s??'—')+
    ' s · Batería: '+(e.bateria_v??d.bateria_v??'—')+' V · Fronteras: '+(e.fronteras_pendientes??'—');
   if(live.png){
    const bytes=live.png.match(/../g).map(x=>parseInt(x,16));
    if(map.src.startsWith('blob:'))URL.revokeObjectURL(map.src);
    map.onload=()=>{map.hidden=false;};
    map.onerror=()=>{map.hidden=true;};
    map.src=URL.createObjectURL(new Blob([new Uint8Array(bytes)],{type:'image/png'}));
   }else map.hidden=true;
  }else map.hidden=true;
 }catch(e){
  button.disabled=true; document.getElementById('mission-start').disabled=true; map.hidden=true;
  document.getElementById('mission-status').textContent='Estado de misión no disponible.';
 }finally{missionLoading=false;}
}
async function startMission(){
 if(!confirm('¿Iniciar exploración simulada?'))return;
 const b=document.getElementById('mission-start'); b.disabled=true;
 try{
  const r=await fetch('/mission-start',{method:'POST',headers:{'Content-Type':'application/json'},body:'{}'});
  if(!r.ok)throw Error('petición rechazada');
  document.getElementById('mission-status').textContent='Arranque solicitado.';
 }catch(e){document.getElementById('mission-status').textContent='No se pudo iniciar: '+e.message;}
}
async function cancelMission(){
 if(!confirm('¿Cancelar la misión de simulación?'))return;
 const button=document.getElementById('mission-cancel'); button.disabled=true;
 try{
  const r=await fetch('/mission-cancel',{method:'POST',
   headers:{'Content-Type':'application/json'},body:'{}'});
  if(!r.ok)throw Error('petición rechazada');
  document.getElementById('mission-status').textContent='Cancelación solicitada.';
 }catch(e){document.getElementById('mission-status').textContent='No se pudo cancelar: '+e.message;}
}
missionPanel.addEventListener('toggle',refreshMission);
setInterval(refreshMission,5000);
function val(id){return parseFloat(document.getElementById(id).value)}
async function act(a, arg){
 const w=document.getElementById('wrap'), o=document.getElementById('out');
 w.classList.add('busy'); o.textContent='⏳ '+a+' …';
 try{
  const r=await fetch('/action',{method:'POST',headers:{'Content-Type':'application/json'},
    body:JSON.stringify({action:a,arg:arg||''})});
  const j=await r.json();
  o.textContent=(j.ok?'✅ ':((j.parcial||j.pendiente)?'⚠️ ':'❌ '))+j.out;
  if(a==='status'&&j.ok){try{
    const s=JSON.parse(j.out), sp=s.velocidades.match(/[\\d.]+/g);
    if(sp){['v','vt','w','wt'].forEach((id,i)=>document.getElementById(id).value=sp[i]);}
  }catch(e){}}
 }catch(e){o.textContent='❌ error de red: '+e;}
 w.classList.remove('busy');
}
async function listMaps(){
 const d=document.getElementById('maps'), o=document.getElementById('out');
 o.textContent='⏳ listando…';
 const r=await fetch('/action',{method:'POST',headers:{'Content-Type':'application/json'},
   body:JSON.stringify({action:'maps_list',arg:''})});
 const j=await r.json();
 if(!j.ok){o.textContent='❌ '+j.out;return}
 const maps=JSON.parse(j.out); o.textContent='✅ '+maps.length+' mapa(s)';
 d.innerHTML=maps.map(m=>`<div style="margin:8px 0;padding:6px 0;border-top:1px solid #333">
   <div>${m.activo?'⭐':'·'} <b>${m.name}</b> <small>${m.kb} KB${m.tipo==='plano'?' · mapa antiguo':''}</small></div>
   ${m.tipo==='version'?`<small>${m.estado==='completo'?'✅ completo':'⚠️ parcial'} · grafo ${m.grafo?'sí (reanudable)':'NO (no reanudable)'}${m.nota?' · '+m.nota.replace(/[<>&]/g,''):''}</small>`:''}
   <div class="row" style="align-items:center;margin:4px 0">
   <button class="b-info" style="margin:0" onclick="showMap('${m.name}')">👁️</button>
   <button class="b-nav" style="margin:0" onclick="act('set_active_map','${m.name}').then(listMaps)">Usar</button>
   ${m.reanudable?`<button class="b-map" style="margin:0" onclick="resumeMap('${m.name}',true)">Retomar desde el primer nodo</button>
   <button class="b-map" style="margin:0" onclick="resumeMap('${m.name}',false)">Retomar desde pose dada</button>`:''}
   <button class="b-stop" style="margin:0" onclick="if(confirm('¿Mover ${m.name} a la papelera?'))act('delete_map','${m.name}').then(listMaps)">🗑️</button>
   </div>
   <small>⬇️ ${m.ficheros.map(e=>`<a style="color:#8ab4ff" href="/download?name=${m.name}&ext=${e}" download>${e}</a>`).join(' · ')}</small>
  </div>`).join('')||'<small>No hay mapas guardados.</small>';
}
function resumeMap(name, first){
 let pose=null;
 if(!first){
  const value=prompt('Pose aproximada en el mapa guardado: x y rumbo (m, m, grados). Separa con espacios.');
  if(value===null)return;
  const fields=value.trim().split(/\\s+/).map(s=>s.replace(',','.'));
  const numbers=fields.map(Number);
  if(fields.length!==3||!fields.every(s=>s.length>0)||!numbers.every(Number.isFinite)){
   alert('Indica tres números finitos: x y rumbo.'); return;
  }
  pose={x:numbers[0],y:numbers[1],yaw_deg:numbers[2]};
 }
 const where=first?'El robot debe estar en la posición y orientación del primer nodo.':
   `Pose en el mapa guardado: ${pose.x} m, ${pose.y} m, ${pose.yaw_deg}°.`;
 if(confirm(`¿Sustituir la sesión de mapeo en memoria por ${name}? Guarda primero el trabajo que quieras conservar. Mantén el robot quieto. ${where}`)){
  act('resume_map',JSON.stringify({name,inicio:first?'primer_nodo':'pose_dada',pose,confirmacion:name}));
 }
}
function showMap(n){
 document.getElementById('mapimg').innerHTML='<img src="/map.png?name='+n+'&t='+Date.now()+'">';
}
</script></body></html>"""


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def _send(self, code, body, ctype):
        data = body if isinstance(body, bytes) else body.encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        u = urlparse(self.path)
        if mission_panel.habilitado() and self.headers.get("Host") not in (
                "127.0.0.1:%d" % self.server.server_port, "localhost:%d" % self.server.server_port):
            self._send(403, "host rechazado", "text/plain")
            return
        if mission_panel.habilitado() and u.path not in ("/", "/index.html", "/mission", "/mission-live", "/lugares-editor"):
            self._send(404, "no existe", "text/plain")
            return
        if u.path in ("/", "/index.html"):
            page = PAGE
            if mission_panel.habilitado():
                page = page.replace("</style>", "#wrap > :not(#mission){display:none}</style>")
                page = page.replace('<p id="mission-progress"></p>', '<p id="mission-progress"></p><p><a href="/lugares-editor" target="_blank" rel="noopener">Editor local de lugares y zonas</a></p>')
            self._send(200, page.replace("__LIDAR_REPOSO__", str(get_lidar_reposo()) if not mission_panel.habilitado() else "0"),
                       "text/html; charset=utf-8")
        elif u.path == "/lugares-editor" and mission_panel.habilitado():
            from pathlib import Path
            try:
                html = (Path(__file__).resolve().parents[1] / "editor" / "lugares.html").read_text(encoding="utf-8")
            except OSError:
                self._send(404, "Editor no disponible", "text/plain")
                return
            self._send(200, html, "text/html; charset=utf-8")
        elif u.path == "/mission":
            d = mission_panel.estado()
            self._send(200, json.dumps(d), "application/json; charset=utf-8")
        elif u.path == "/mission-live":
            self._send(200, json.dumps(mission_panel.muestra()), "application/json; charset=utf-8")
        elif u.path == "/diagnostico":
            self._send(200, json.dumps(_diagnostics.get()), "application/json; charset=utf-8")
        elif u.path == "/download":
            q = parse_qs(u.query)
            name = q.get("name", [""])[0]
            ext = q.get("ext", [""])[0]
            path = map_versions.file_path(MAPS_DIR, name, ext)
            if not path:
                self._send(404, "no existe", "text/plain; charset=utf-8")
                return
            fname = os.path.basename(path)
            if fname == "info.json":
                fname = name + "_info.json"
            with open(path, "rb") as f:
                data = f.read()
            self.send_response(200)
            self.send_header("Content-Type", "application/octet-stream")
            self.send_header("Content-Disposition",
                             'attachment; filename="%s"' % fname)
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)
        elif u.path == "/map.png":
            name = parse_qs(u.query).get("name", ["casa"])[0]
            pgm = map_versions.file_path(MAPS_DIR, name, "pgm")
            if not pgm:
                self._send(404, "no existe", "text/plain; charset=utf-8")
                return
            try:
                self._send(200, pgm_to_png(pgm), "image/png")
            except Exception as e:  # noqa: BLE001
                self._send(404, "error: %s" % e, "text/plain; charset=utf-8")
        else:
            self._send(404, "no existe", "text/plain; charset=utf-8")

    def do_POST(self):
        if mission_panel.habilitado() and self.headers.get("Host") not in (
                "127.0.0.1:%d" % self.server.server_port, "localhost:%d" % self.server.server_port):
            self._send(403, "host rechazado", "text/plain")
            return
        if mission_panel.habilitado() and self.path not in ("/mission-start", "/mission-cancel"):
            self._send(404, "no existe", "text/plain")
            return
        if self.path in ("/mission-cancel", "/mission-start"):
            origin = self.headers.get("Origin")
            host = self.headers.get("Host")
            if (self.headers.get_content_type() != "application/json"
                    or (origin and origin not in ("http://" + (host or ""), "https://" + (host or "")))):
                self._send(403, "rechazado", "text/plain")
                return
            ok = mission_panel.cancelar() if self.path == "/mission-cancel" else mission_panel.iniciar()
            self._send(200 if ok else 409, "solicitada" if ok else "no disponible", "text/plain")
            return
        if self.path != "/action":
            self._send(404, "no existe", "text/plain; charset=utf-8")
            return
        try:
            n = int(self.headers.get("Content-Length", 0))
            req = json.loads(self.rfile.read(n) or b"{}")
            with _lock:
                code, out = do_action(req.get("action", ""), req.get("arg", ""))
            self._send(200, json.dumps({"ok": code == 0, "out": out,
                                        "parcial": code == map_versions.PARCIAL,
                                        "pendiente": code == map_versions.PENDIENTE},
                                       ensure_ascii=False), "application/json; charset=utf-8")
        except Exception as e:  # noqa: BLE001 — el panel nunca debe caerse
            self._send(200, json.dumps({"ok": False, "out": "error: %s" % e},
                                       ensure_ascii=False), "application/json; charset=utf-8")


if __name__ == "__main__":
    if os.environ.get("ROBOT_MISION_SIM") == "1" and not mission_panel.habilitado():
        raise SystemExit("Configuración de simulación inválida")
    if mission_panel.habilitado():
        ThreadingHTTPServer(("127.0.0.1", 18080), Handler).serve_forever()
    else:
        ThreadingHTTPServer(("0.0.0.0", 8080), Handler).serve_forever()
