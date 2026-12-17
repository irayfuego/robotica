#!/usr/bin/env python3
"""Guardado de mapas por versiones (solo biblioteca estandar).

Cada guardado crea un directorio NUEVO  MAPS_DIR/<AAAA-MM-DD_HH-MM-SS>_<etiqueta>/
con: <version>.yaml + <version>.pgm (par de navegacion Nav2),
<version>.posegraph + <version>.data (grafo de slam_toolbox, reanudable) e info.json.

Diseno:
  * Se guarda primero en un directorio temporal privado (.tmp-*, 0700, creado con
    mkdir exclusivo) y solo si pasa las comprobaciones se PROMUEVE con os.rename
    (atomico) al nombre final. Nunca se sobrescribe una version existente.
  * Si falla el par de navegacion, no queda nada: el temporal se BORRA y el motivo
    (con la salida del comando) va en el mensaje devuelto al panel.
  * Si falla solo el grafo, la version se guarda con estado "parcial" (info.json y
    mensaje explicitos): sirve para navegar pero no para reanudar el mapeo.
  * El codigo de salida de cada comando se captura DIRECTAMENTE (sin pipelines).
  * La ejecucion de comandos es inyectable: runner(argv, timeout) -> (codigo, salida).
    Codigo 124 = timeout.

La reanudacion solicita cargar el grafo con /slam_toolbox/deserialize_map.
El acuse sin campos requiere verificar el resultado en el mapeador.
"""
import json
import math
import os
import re
import secrets
import shutil
import signal
import stat
import subprocess
import time
from datetime import datetime

OK = 0
ERROR = 1
PARCIAL = 2          # guardado, pero incompleto (el panel lo muestra como aviso)
PENDIENTE = 3        # acuse ROS sin confirmacion de que se cargo el grafo
TIMEOUT = 124

DEFAULT_LABEL = "casa"
PAPELERA = ".papelera"
SERIALIZE_SERVICE = "/slam_toolbox/serialize_map"
SERIALIZE_TYPE = "slam_toolbox/srv/SerializePoseGraph"
DESERIALIZE_SERVICE = "/slam_toolbox/deserialize_map"
DESERIALIZE_TYPE = "slam_toolbox/srv/DeserializePoseGraph"
DESERIALIZE_TIMEOUT = 60
START_AT_FIRST_NODE = 1
START_AT_GIVEN_POSE = 2
SLAM_PACKAGE = "ros-jazzy-slam-toolbox"
MAP_SAVER_TIMEOUT = 40
# Espera de map_saver_cli a recibir /map. Su valor por defecto (2 s) es demasiado
# justo: en un ensayo aislado fallo 10 de 17 veces; con 10 s, 0 de 17.
MAP_WAIT_S = 10.0
# Consultas al grafo ROS sin el daemon de ros2: recien arrancado (tras reiniciar, o en
# otro dominio) devuelve listados incompletos y el grafo salia como "no disponible".
DISCOVERY_SPIN_S = 3
SERVICE_LIST_TIMEOUT = 20
SERIALIZE_TIMEOUT = 60
FILE_TIME_TOLERANCE = 2.0   # s, granularidad de mtime del sistema de ficheros

VERSION_RE = re.compile(r"^\d{4}-\d{2}-\d{2}_\d{2}-\d{2}-\d{2}_[A-Za-z0-9_-]+$")
PLAIN_RE = re.compile(r"^[A-Za-z0-9_-]+$")
VERSION_EXTS = ("yaml", "pgm", "posegraph", "data", "json")
PLAIN_EXTS = ("yaml", "pgm")


# --------------------------------------------------------------------------- #
# Entorno ROS y ejecutor de comandos
# --------------------------------------------------------------------------- #
def ros_env(ws, base=None):
    """Entorno identico al de robot_start.sh (para que los comandos vean a los nodos)."""
    env = dict(base if base is not None else os.environ)
    env["ROS_DOMAIN_ID"] = "0"
    env.pop("ROS_AUTOMATIC_DISCOVERY_RANGE", None)   # anularia el perfil Fast DDS
    env.pop("ROS_LOCALHOST_ONLY", None)
    env["FASTRTPS_DEFAULT_PROFILES_FILE"] = ws + "/deploy/config/fastdds_local.xml"
    env["ROS_STATIC_PEERS"] = "127.0.0.1"
    return env


def make_ros_runner(ws, base_env=None):
    """Devuelve runner(argv, timeout) que ejecuta argv con el entorno ROS cargado.

    argv es una lista (sin shell, sin pipelines): se pasa a bash como "$@" tras
    hacer source de ROS y del workspace, asi el codigo de salida es el del comando.
    """
    env = ros_env(ws, base_env)
    script = ('source /opt/ros/jazzy/setup.bash && '
              'source "$0/install/setup.bash" && exec "$@"')

    def runner(argv, timeout):
        return _run(["bash", "-c", script, ws] + list(argv), timeout, env)
    return runner


def _run(cmd, timeout, env=None):
    try:
        p = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                             text=True, env=env, start_new_session=True)
    except OSError as e:
        return 127, "no se pudo ejecutar: %s" % e
    try:
        out, _ = p.communicate(timeout=timeout)
        return p.returncode, (out or "").strip()
    except subprocess.TimeoutExpired:
        try:
            os.killpg(p.pid, signal.SIGKILL)     # mata tambien al hijo ros2
        except (AttributeError, OSError):
            p.kill()
        p.communicate()
        return TIMEOUT, "timeout tras %ss" % timeout


# --------------------------------------------------------------------------- #
# Validaciones
# --------------------------------------------------------------------------- #
def sanitize_label(label):
    label = "".join(c for c in (label or "") if c in
                    "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-")
    return label[:40] or DEFAULT_LABEL


def parse_map_yaml(text):
    """Lector minimo del YAML plano de map_saver (clave: valor, listas en linea)."""
    out = {}
    for line in text.splitlines():
        line = line.split("#", 1)[0].rstrip()
        if not line.strip() or ":" not in line or line[0] in " \t":
            continue
        k, v = line.split(":", 1)
        v = v.strip()
        if v.startswith("[") and v.endswith("]"):
            items = [x.strip() for x in v[1:-1].split(",") if x.strip()]
            val = []
            for x in items:
                try:
                    val.append(float(x))
                except ValueError:
                    val.append(x)
        elif len(v) >= 2 and v[0] == v[-1] and v[0] in "'\"":
            val = v[1:-1]
        else:
            try:
                val = float(v)
            except ValueError:
                val = v
        out[k.strip()] = val
    return out


def parse_pgm_header(data):
    """-> (ancho, alto, maxval, offset_datos). Lanza ValueError si no es P5 valido."""
    if not data.startswith(b"P5"):
        raise ValueError("cabecera PGM no es P5")
    pos, fields = 2, []
    while len(fields) < 3:
        while pos < len(data) and data[pos:pos + 1].isspace():
            pos += 1
        if pos >= len(data):
            raise ValueError("cabecera PGM truncada")
        if data[pos:pos + 1] == b"#":
            while pos < len(data) and data[pos:pos + 1] != b"\n":
                pos += 1
            continue
        start = pos
        while pos < len(data) and not data[pos:pos + 1].isspace():
            pos += 1
        try:
            fields.append(int(data[start:pos]))
        except ValueError:
            raise ValueError("cabecera PGM con valor no numerico")
    if pos >= len(data):
        raise ValueError("cabecera PGM truncada")
    pos += 1  # un unico whitespace tras maxval
    w, h, maxv = fields
    if w <= 0 or h <= 0:
        raise ValueError("PGM con ancho/alto no validos (%dx%d)" % (w, h))
    if not (1 <= maxv <= 65535):
        raise ValueError("PGM con maxval no valido (%d)" % maxv)
    return w, h, maxv, pos


def _num(x):
    return isinstance(x, float) and math.isfinite(x)


def validate_nav_pair(folder, name, t0):
    """Comprueba el par yaml+pgm de `folder`. -> (lista_de_problemas, meta_dict)."""
    problems, meta = [], {}
    ypath = os.path.join(folder, name + ".yaml")
    ppath = os.path.join(folder, name + ".pgm")
    for p in (ypath, ppath):
        if not os.path.isfile(p):
            problems.append("no existe %s" % os.path.basename(p))
        elif os.path.getsize(p) == 0:
            problems.append("%s esta vacio" % os.path.basename(p))
        elif os.path.getmtime(p) < t0 - FILE_TIME_TOLERANCE:
            problems.append("%s no es nuevo (fecha anterior al guardado)" % os.path.basename(p))
    if problems:
        return problems, meta

    try:
        with open(ypath, encoding="utf-8") as f:
            y = parse_map_yaml(f.read())
    except (OSError, UnicodeDecodeError) as e:
        return ["no se pudo leer el YAML: %s" % e], meta
    image = y.get("image")
    if not isinstance(image, str) or not image:
        problems.append("YAML sin campo image")
    elif os.path.isabs(image) or image.startswith(("/", "\\")) or re.match(r"^[A-Za-z]:", image):
        problems.append("YAML con image absoluto (%s)" % image)
    elif image != name + ".pgm":
        problems.append("YAML con image=%s: no apunta a %s.pgm de esta carpeta" % (image, name))
    res = y.get("resolution")
    if not (_num(res) and res > 0):
        problems.append("resolution no valida (%r)" % (res,))
    origin = y.get("origin")
    if not (isinstance(origin, list) and len(origin) == 3 and all(_num(v) for v in origin)):
        problems.append("origin debe tener 3 numeros (%r)" % (origin,))
    mode = y.get("mode", "trinary")
    if mode not in ("trinary", "scale", "raw"):
        problems.append("mode no valido (%r)" % (mode,))
    if "negate" in y and y["negate"] not in (0.0, 1.0):
        problems.append("negate no valido (%r)" % (y["negate"],))
    occ, free = y.get("occupied_thresh"), y.get("free_thresh")
    if occ is not None or free is not None:
        if not (_num(occ) and _num(free) and 0 <= free < occ <= 1):
            problems.append("umbrales incoherentes (free=%r occupied=%r)" % (free, occ))

    try:
        with open(ppath, "rb") as f:
            data = f.read()
        w, h, maxv, off = parse_pgm_header(data)
        bpp = 2 if maxv > 255 else 1
        if len(data) != off + w * h * bpp:
            problems.append("PGM truncado o con tamano inesperado (%d bytes, esperados %d)"
                            % (len(data), off + w * h * bpp))
        meta.update({"ancho": w, "alto": h})
    except (OSError, ValueError) as e:
        problems.append("PGM no valido: %s" % e)
    if _num(res):
        meta["resolucion"] = res
    if isinstance(origin, list):
        meta["origen"] = origin
    return problems, meta


def _fresh_nonempty(path, t0):
    return (os.path.isfile(path) and os.path.getsize(path) > 0
            and os.path.getmtime(path) >= t0 - FILE_TIME_TOLERANCE)


# --------------------------------------------------------------------------- #
# Guardado
# --------------------------------------------------------------------------- #
def _tail(text, n=400):
    text = (text or "").strip()
    return text if len(text) <= n else "..." + text[-n:]


def _unique_version_name(maps_dir, label, clock):
    base = "%s_%s" % (datetime.fromtimestamp(clock()).strftime("%Y-%m-%d_%H-%M-%S"), label)
    name, i = base, 1
    while os.path.lexists(os.path.join(maps_dir, name)):
        i += 1
        name = "%s-%d" % (base, i)
    return name


def _make_private_tmp(maps_dir, name):
    for _ in range(20):
        path = os.path.join(maps_dir, ".tmp-%s-%d-%s" % (name, os.getpid(), secrets.token_hex(4)))
        try:
            os.mkdir(path, 0o700)       # exclusivo: falla si existe
        except FileExistsError:
            continue
        os.chmod(path, 0o700)
        return path
    raise OSError("no se pudo crear un directorio temporal privado")


def _clean_stale_tmp(maps_dir, max_age=3600):
    try:
        for f in os.listdir(maps_dir):
            p = os.path.join(maps_dir, f)
            if f.startswith(".tmp-") and os.path.isdir(p) and time.time() - os.path.getmtime(p) > max_age:
                shutil.rmtree(p, ignore_errors=True)
    except OSError:
        pass


def _ros_query(*args):
    """argv de una consulta ros2 que descubre por si misma, sin usar el daemon."""
    return ["ros2", *args, "--no-daemon", "--spin-time", str(DISCOVERY_SPIN_S)]


def _service_types(out):
    """Salida de `ros2 service list -t` -> {servicio: tipo}."""
    found = {}
    for line in out.splitlines():
        m = re.fullmatch(r"\s*(/\S+)\s+\[([^\]\s]+)\]\s*", line)
        if m:
            found[m.group(1)] = m.group(2)
    return found


def _graph_service_available(runner):
    code, out = runner(_ros_query("service", "list"), SERVICE_LIST_TIMEOUT)
    if code != 0:
        return False, "no se pudo consultar los servicios ROS (codigo %d: %s)" % (code, _tail(out, 150))
    if SERIALIZE_SERVICE not in [l.strip() for l in out.splitlines()]:
        return False, "servicio %s no disponible (slam_toolbox no esta en marcha o no esta en modo mapeo)" % SERIALIZE_SERVICE
    return True, ""


def _save_graph(runner, folder, name, t0):
    """-> (ok, motivo)."""
    ok, why = _graph_service_available(runner)
    if not ok:
        return False, why
    prefix = os.path.join(folder, name)
    code, out = runner(["ros2", "service", "call", SERIALIZE_SERVICE, SERIALIZE_TYPE,
                        "{filename: '%s'}" % prefix], SERIALIZE_TIMEOUT)
    if code == TIMEOUT:
        return False, "timeout al llamar a %s" % SERIALIZE_SERVICE
    if code != 0:
        return False, "la llamada a %s fallo (codigo %d: %s)" % (SERIALIZE_SERVICE, code, _tail(out, 200))
    m = re.search(r"result\s*=\s*(\d+)", out)
    if not m:
        return False, "respuesta de %s ilegible: %s" % (SERIALIZE_SERVICE, _tail(out, 200))
    if int(m.group(1)) != 0:
        return False, "slam_toolbox devolvio result=%s (255 = no pudo escribir el fichero)" % m.group(1)
    bad = [e for e in ("posegraph", "data") if not _fresh_nonempty("%s.%s" % (prefix, e), t0)]
    if bad:
        return False, "result=0 pero faltan o estan vacios: %s" % ", ".join(
            "%s.%s" % (name, e) for e in bad)
    return True, ""


def _slam_version(runner):
    code, out = runner(["dpkg-query", "-W", "-f=${Version}", SLAM_PACKAGE], 10)
    return out.strip() if code == 0 and out.strip() else None


def _write_json(path, obj):
    tmp = path + ".new"
    with open(tmp, "w", encoding="utf-8", newline="\n") as f:
        json.dump(obj, f, ensure_ascii=False, indent=1)
        f.write("\n")
    os.replace(tmp, path)


def save_version(maps_dir, label, note, runner, clock=time.time, mode=None):
    """Guarda una version nueva. -> (codigo, mensaje); codigo OK/ERROR/PARCIAL."""
    label = sanitize_label(label)
    note = (note or "").strip()[:500]
    try:
        os.makedirs(maps_dir, exist_ok=True)
        _clean_stale_tmp(maps_dir)
        name = _unique_version_name(maps_dir, label, clock)
        tmp = _make_private_tmp(maps_dir, name)
    except OSError as e:
        return ERROR, "No se guardo el mapa: %s" % e
    t0 = time.time()
    try:
        return _save_into(maps_dir, tmp, name, label, note, runner, clock, mode, t0)
    except Exception as e:  # noqa: BLE001 — nunca dejar un temporal huerfano
        shutil.rmtree(tmp, ignore_errors=True)
        return ERROR, "No se guardo el mapa (error inesperado): %s" % e


def _save_into(maps_dir, tmp, name, label, note, runner, clock, mode, t0):
    # 1) par de navegacion
    code, out = runner(["ros2", "run", "nav2_map_server", "map_saver_cli",
                        "-f", os.path.join(tmp, name), "--fmt", "pgm",
                        "--ros-args", "-p", "save_map_timeout:=%.1f" % MAP_WAIT_S],
                       MAP_SAVER_TIMEOUT)
    if code != 0:
        shutil.rmtree(tmp, ignore_errors=True)
        motivo = ("timeout de map_saver_cli (%ss)" % MAP_SAVER_TIMEOUT if code == TIMEOUT
                  else "map_saver_cli fallo (codigo %d)" % code)
        return ERROR, "No se guardo el mapa: %s. No se creo ninguna version.\n%s" % (motivo, _tail(out))
    problems, meta = validate_nav_pair(tmp, name, t0)
    if problems:
        shutil.rmtree(tmp, ignore_errors=True)
        return ERROR, ("No se guardo el mapa: map_saver_cli salio con 0 pero el resultado no es "
                       "valido: %s. No se creo ninguna version.\n%s" % ("; ".join(problems), _tail(out)))

    # 2) grafo de slam_toolbox
    graph_ok, graph_why = _save_graph(runner, tmp, name, t0)

    # 3) info.json y promocion atomica
    estado = "completo" if graph_ok else "parcial"
    info = {
        "version": name, "etiqueta": label,
        "fecha": datetime.fromtimestamp(clock()).isoformat(timespec="seconds"),
        "estado": estado,
        "guardado": {"navegacion": True, "grafo": graph_ok},
        "fallos": [] if graph_ok else ["grafo: " + graph_why],
        "mapa": meta,
        "slam_toolbox": _slam_version(runner),
        "modo_robot": mode,
        "nota": note,
        "ficheros": sorted(f for f in os.listdir(tmp) if f != "info.json") + ["info.json"],
    }
    _write_json(os.path.join(tmp, "info.json"), info)
    final = os.path.join(maps_dir, name)
    if os.path.lexists(final):          # carrera improbable (el panel serializa con un lock)
        shutil.rmtree(tmp, ignore_errors=True)
        return ERROR, "No se guardo el mapa: ya existe %s (no se sobrescribe)." % name
    os.rename(tmp, final)

    where = "%s (%dx%d, %.3f m/px)" % (name, meta.get("ancho", 0), meta.get("alto", 0),
                                       meta.get("resolucion", 0.0))
    if graph_ok:
        return OK, "Version guardada y verificada: %s. Completa: mapa de navegacion + grafo reanudable." % where
    return PARCIAL, ("PARCIAL. Mapa de navegacion guardado y verificado: %s; grafo NO guardado: %s "
                     "-- no se podra reanudar este mapeo." % (where, graph_why))


# --------------------------------------------------------------------------- #
# Listado, resolucion segura de ids, activar, borrar, notas
# --------------------------------------------------------------------------- #
def _read_info(folder, name):
    try:
        with open(os.path.join(folder, "info.json"), encoding="utf-8") as f:
            d = json.load(f)
        return d if isinstance(d, dict) else {}
    except (OSError, ValueError):
        return {}


def _version_dirs(maps_dir):
    try:
        names = sorted(os.listdir(maps_dir), reverse=True)
    except OSError:
        return []
    return [n for n in names if VERSION_RE.match(n)
            and os.path.isfile(os.path.join(maps_dir, n, n + ".yaml"))
            and os.path.isdir(os.path.join(maps_dir, n)) and not os.path.islink(os.path.join(maps_dir, n))]


def _plain_names(maps_dir):
    try:
        names = sorted(os.listdir(maps_dir))
    except OSError:
        return []
    return [f[:-5] for f in names if f.endswith(".yaml") and f != "dummy.yaml"
            and PLAIN_RE.match(f[:-5]) and os.path.isfile(os.path.join(maps_dir, f))]


def resolve(maps_dir, ident):
    """Valida un id recibido por HTTP. -> (tipo, carpeta, nombre) o None.

    Solo acepta nombres que existan en el listado; rechaza '..', '/', rutas absolutas.
    Si coincide con una version y con un mapa plano, gana la version.
    """
    if not isinstance(ident, str) or not (VERSION_RE.match(ident) or PLAIN_RE.match(ident)):
        return None
    if ident in _version_dirs(maps_dir):
        return "version", os.path.join(maps_dir, ident), ident
    if ident in _plain_names(maps_dir):
        return "plano", maps_dir, ident
    return None


def yaml_path(maps_dir, ident):
    r = resolve(maps_dir, ident)
    return os.path.join(r[1], r[2] + ".yaml") if r else None


def file_path(maps_dir, ident, ext):
    """Ruta de un fichero descargable/visible del mapa `ident`, o None."""
    r = resolve(maps_dir, ident)
    if not r:
        return None
    tipo, folder, name = r
    if ext not in (VERSION_EXTS if tipo == "version" else PLAIN_EXTS):
        return None
    path = os.path.join(folder, "info.json" if ext == "json" else "%s.%s" % (name, ext))
    return path if os.path.isfile(path) else None


def _complete_graph(info, name):
    saved = info.get("guardado")
    return (info.get("version") == name and info.get("estado") == "completo"
            and isinstance(saved, dict) and saved.get("navegacion") is True
            and saved.get("grafo") is True)


def _resume_prefix(maps_dir, ident):
    if not isinstance(ident, str) or not VERSION_RE.fullmatch(ident):
        raise ValueError("Elija una versión guardada completa.")
    found = resolve(maps_dir, ident)
    if not found or found[0] != "version":
        raise ValueError("La versión no existe o no es un directorio de mapas válido.")
    _, folder, name = found
    prefix = os.path.abspath(os.path.join(folder, name))
    paths = [os.path.join(folder, "info.json")]
    paths.extend(prefix + "." + ext for ext in ("yaml", "pgm", "posegraph", "data"))
    for path in paths:
        st = os.lstat(path)
        if not stat.S_ISREG(st.st_mode) or st.st_size == 0:
            raise ValueError("Archivo vacío, enlazado o irregular: " + os.path.basename(path))
    if not _complete_graph(_read_info(folder, name), name):
        raise ValueError("La versión no está registrada como completa con grafo.")
    problems, _ = validate_nav_pair(folder, name, 0)
    if problems:
        raise ValueError("Pareja YAML/PGM inválida: " + "; ".join(problems))
    return prefix


def _initial_pose(start, pose):
    if start == "primer_nodo" and pose is None:
        return START_AT_FIRST_NODE, {"x": 0.0, "y": 0.0, "theta": 0.0}
    if start != "pose_dada" or not isinstance(pose, dict):
        raise ValueError("Elija el primer nodo o indique x, y y rumbo de la pose guardada.")
    values = (pose.get("x"), pose.get("y"), pose.get("yaw_deg"))
    if any(type(value) not in (int, float) for value in values):
        raise ValueError("Introduzca x, y y rumbo como números finitos.")
    x, y, yaw = map(float, values)
    if not all(map(math.isfinite, (x, y, yaw))):
        raise ValueError("Introduzca x, y y rumbo como números finitos.")
    return START_AT_GIVEN_POSE, {"x": x, "y": y, "theta": math.radians(math.remainder(yaw, 360))}


def resume_version(maps_dir, ident, start, pose, confirmation, runner, mode):
    """Solicita reemplazar el grafo en memoria. Nunca confirma la relocalización."""
    if mode != "mapping":
        return ERROR, "Retomar está disponible solo en modo Mapeo."
    if not isinstance(ident, str) or confirmation != ident:
        return ERROR, "Confirme que desea sustituir la sesión actual por la versión elegida."
    try:
        prefix = _resume_prefix(maps_dir, ident)
        match_type, initial_pose = _initial_pose(start, pose)
    except (OSError, ValueError, OverflowError) as exc:
        return ERROR, "No se solicitó retomar: %s" % exc

    code, out = runner(_ros_query("lifecycle", "get", "/slam_toolbox"), SERVICE_LIST_TIMEOUT)
    if code != 0 or "active [3]" not in map(str.strip, out.splitlines()):
        return ERROR, "No se solicitó retomar: SLAM Toolbox no está activo (%s)." % _tail(out, 150)
    code, out = runner(_ros_query("service", "list", "-t"), SERVICE_LIST_TIMEOUT)
    if code != 0 or _service_types(out).get(DESERIALIZE_SERVICE) != DESERIALIZE_TYPE:
        return ERROR, "No se solicitó retomar: servicio ROS ausente o de tipo inesperado (%s)." % _tail(out, 150)
    request = json.dumps({"filename": prefix, "match_type": match_type, "initial_pose": initial_pose},
                         allow_nan=False)
    code, out = runner(["ros2", "service", "call", DESERIALIZE_SERVICE, DESERIALIZE_TYPE, request],
                       DESERIALIZE_TIMEOUT)
    ack = re.search(r"(?m)^response:[ \t]*\r?\n"
                    r"slam_toolbox\.srv\.DeserializePoseGraph_Response\(\)[ \t]*\r?$", out)
    if code != 0 or not ack:
        return ERROR, ("Carga indeterminada (%s). Compruebe el mapa y el log antes de volver a intentarlo."
                       % _tail(out, 250))
    return PENDIENTE, ("SLAM Toolbox respondió para %s, sin confirmar el resultado. "
                       "Verifique el mapa, el primer ajuste de pose y el log antes de continuar." % ident)


def list_maps(maps_dir, active_yaml):
    """Versiones (mas nuevas primero) y despues mapas planos antiguos."""
    items = []
    for n in _version_dirs(maps_dir):
        folder = os.path.join(maps_dir, n)
        info = _read_info(folder, n)
        exts = [e for e in VERSION_EXTS if file_path(maps_dir, n, e)]
        pgm = os.path.join(folder, n + ".pgm")
        graph = "posegraph" in exts and "data" in exts
        items.append({
            "name": n, "tipo": "version",
            "estado": info.get("estado") or ("completo" if graph else "parcial"),
            "grafo": graph, "reanudable": graph and _complete_graph(info, n),
            "etiqueta": info.get("etiqueta", ""),
            "fecha": info.get("fecha", ""), "nota": info.get("nota", ""),
            "kb": os.path.getsize(pgm) // 1024 if os.path.exists(pgm) else 0,
            "activo": os.path.join(folder, n + ".yaml") == active_yaml,
            "ficheros": exts})
    for n in _plain_names(maps_dir):
        pgm = os.path.join(maps_dir, n + ".pgm")
        items.append({
            "name": n, "tipo": "plano", "estado": None, "grafo": False,
            "etiqueta": "", "fecha": "", "nota": "",
            "kb": os.path.getsize(pgm) // 1024 if os.path.exists(pgm) else 0,
            "activo": os.path.join(maps_dir, n + ".yaml") == active_yaml,
            "ficheros": [e for e in PLAIN_EXTS if file_path(maps_dir, n, e)]})
    return items


def activate(maps_dir, ident, map_file):
    """Escribe la ruta del YAML en map_file. -> (codigo, mensaje)."""
    y = yaml_path(maps_dir, ident)
    if not y:
        return ERROR, "no existe el mapa %r" % (ident,)
    with open(map_file, "w") as f:
        f.write(y + "\n")
    return OK, ("Mapa activo para navegacion: %s. Se usara la proxima vez que entres "
                "(o reinicies) el modo Navegación." % ident)


def delete(maps_dir, ident, active_yaml, clock=time.time):
    """Mueve el mapa a MAPS_DIR/.papelera/. No permite borrar el activo."""
    r = resolve(maps_dir, ident)
    if not r:
        return ERROR, "no existe el mapa %r" % (ident,)
    tipo, folder, name = r
    y = os.path.join(folder, name + ".yaml")
    if y == active_yaml:
        return ERROR, "es el mapa ACTIVO de navegacion; activa otro antes de borrarlo"
    papelera = os.path.join(maps_dir, PAPELERA)
    os.makedirs(papelera, exist_ok=True)
    stamp = datetime.fromtimestamp(clock()).strftime("%Y%m%d-%H%M%S")
    dest = os.path.join(papelera, name)
    if os.path.lexists(dest):
        dest = "%s-%s-%s" % (dest, stamp, secrets.token_hex(2))
    if tipo == "version":
        os.rename(folder, dest)
    else:
        os.mkdir(dest)
        for ext in PLAIN_EXTS:
            p = os.path.join(folder, "%s.%s" % (name, ext))
            if os.path.exists(p):
                os.rename(p, os.path.join(dest, os.path.basename(p)))
    return OK, "Mapa %s movido a la papelera (%s/%s)." % (name, PAPELERA, os.path.basename(dest))


def set_note(maps_dir, ident, note):
    """Actualiza la nota libre (zonas cubiertas) de una version."""
    r = resolve(maps_dir, ident)
    if not r or r[0] != "version":
        return ERROR, "solo las versiones tienen nota"
    info = _read_info(r[1], r[2])
    if not info:
        return ERROR, "la version no tiene info.json legible"
    info["nota"] = (note or "").strip()[:500]
    _write_json(os.path.join(r[1], "info.json"), info)
    return OK, "Nota guardada en %s." % ident
