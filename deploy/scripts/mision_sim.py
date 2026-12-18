#!/usr/bin/env python3
"""Adaptador de SIMULACION para mision.py (usa rclpy; solo en el dominio aislado 77).

Lanza explorar.launch.py (simulador + SLAM + Nav2 + explorador) en su propio grupo de
procesos, escucha /explorador/estado y llama a los servicios /explorador/*.
Las versiones se guardan SOLO en --dir-versiones (nunca ~/maps) y «activar» en simulacion
se limita a escribir activo.txt dentro de ese directorio.
"""
import json
import os
import signal
import subprocess
import sys
import threading
import time

import map_versions as mv
from mision import Plataforma


EDAD_MAX_ESTADO_S = 5.0


def _exigir_dominio_77():
    if (os.environ.get("ROS_DOMAIN_ID") != "77"
            or os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST"):
        sys.stderr.write("mision_sim: requiere ROS_DOMAIN_ID=77 y "
                         "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST (ensayo aislado)\n")
        sys.exit(2)


class AdaptadorSim(Plataforma):
    def __init__(self, mundo, dir_versiones, tiempo_max_s=1800.0, log_launch=None,
                 vista=None):
        _exigir_dominio_77()
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String
        from std_srvs.srv import Trigger
        self._rclpy = rclpy
        self._Trigger = Trigger
        self.mundo = os.path.abspath(mundo)
        self.dir_versiones = os.path.abspath(dir_versiones)
        if os.path.abspath(os.path.expanduser("~/maps")) == self.dir_versiones:
            sys.stderr.write("mision_sim: --dir-versiones no puede ser ~/maps\n")
            sys.exit(2)
        os.makedirs(self.dir_versiones, exist_ok=True)
        self.tiempo_max_s = tiempo_max_s
        self.log_launch = log_launch or os.path.join(self.dir_versiones, "launch.log")
        self._proc = None
        self._estado = None
        self._t_estado = None
        self._lock = threading.Lock()
        rclpy.init()
        self.node = rclpy.create_node("mision_sim")
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node.create_subscription(String, "/explorador/estado", self._on_estado, qos)
        self.cli_iniciar = self.node.create_client(Trigger, "/explorador/iniciar")
        self.cli_cancelar = self.node.create_client(Trigger, "/explorador/cancelar")
        self.cli_volver = self.node.create_client(Trigger, "/explorador/volver")
        # Vista en vivo para el panel: este proceso ya escucha al explorador durante toda la
        # misión, así que también escucha /map y deja un JSON pequeño que el panel solo lee.
        self._vista = None
        if vista:
            from nav_msgs.msg import OccupancyGrid
            import vista_mision
            self._vista = vista_mision.EscritorVista(vista, time.time())
            self.node.create_subscription(OccupancyGrid, "/map", self._on_mapa, qos)
            self.node.create_timer(2.0, self._escribir_vista)
        self._ex = SingleThreadedExecutor()
        self._ex.add_node(self.node)
        self._hilo = threading.Thread(target=self._ex.spin, daemon=True)
        self._hilo.start()
        self._runner = lambda argv, timeout: mv._run(argv, timeout, dict(os.environ))

    # ------------------------------------------------------------- ROS
    def _on_estado(self, msg):
        try:
            d = json.loads(msg.data)
        except ValueError:
            return
        if isinstance(d, dict):
            with self._lock:
                self._estado = d
                self._t_estado = time.monotonic()

    def _on_mapa(self, m):
        sello = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self._vista.mapa(m.info.width, m.info.height, m.data, sello)

    def _escribir_vista(self):
        with self._lock:
            d = dict(self._estado) if isinstance(self._estado, dict) else None
        try:
            self._vista.escribir(d)
        except OSError:
            pass

    def _llamar(self, cli, espera_s=5.0):
        """Llama a un Trigger sin bloquear el hilo principal mas de espera_s. -> (ok, msg)."""
        if not cli.wait_for_service(timeout_sec=2.0):
            return False, "servicio no disponible"
        fut = cli.call_async(self._Trigger.Request())
        hecho = threading.Event()
        fut.add_done_callback(lambda _f: hecho.set())
        if not hecho.wait(espera_s):
            return False, "sin respuesta"
        try:
            r = fut.result()
            return bool(r.success), r.message
        except Exception as e:  # noqa: BLE001
            return False, str(e)

    # ------------------------------------------------------------- Plataforma
    def ahora(self):
        return time.monotonic()

    def comprobar_previas(self):
        problemas = []
        if not os.path.isfile(self.mundo):
            problemas.append("no existe el mundo %s" % self.mundo)
        if self._launch_en_dominio_77():
            problemas.append("ya hay un explorar.launch.py en el dominio 77")
        return problemas

    @staticmethod
    def _launch_en_dominio_77():
        """True si hay un explorar.launch.py cuyo entorno tiene ROS_DOMAIN_ID=77
        (otros ensayos en otros dominios, p. ej. el 78, no cuentan)."""
        for pid in os.listdir("/proc"):
            if not pid.isdigit() or int(pid) == os.getpid():
                continue
            try:
                with open("/proc/%s/cmdline" % pid, "rb") as f:
                    cmd = f.read()
                if b"explorar.launch.py" not in cmd or b"ros2" not in cmd:
                    continue
                with open("/proc/%s/environ" % pid, "rb") as f:
                    if b"ROS_DOMAIN_ID=77\0" in f.read() + b"\0":
                        return True
            except OSError:
                continue
        return False

    def arrancar(self, grafo_ref):
        cmd = ["ros2", "launch", "robotica_bringup", "explorar.launch.py", "sim:=true",
               "mundo:=%s" % self.mundo, "autoarranque:=false",
               "tiempo_max_s:=%g" % self.tiempo_max_s]
        if grafo_ref:
            cmd.append("slam_grafo:=%s" % grafo_ref)
        with self._lock:              # solo cuentan muestras de este lanzamiento
            self._estado = None
            self._t_estado = None
        self._log = open(self.log_launch, "ab")
        self._proc = subprocess.Popen(cmd, stdout=self._log, stderr=subprocess.STDOUT,
                                      start_new_session=True)

    def listo(self):
        if self._proc is None or self._proc.poll() is not None:
            raise RuntimeError("el launch ha terminado (codigo %s)"
                               % (None if self._proc is None else self._proc.returncode))
        with self._lock:
            e = self._estado
        return bool(e and e.get("estado") == "inactivo" and e.get("tiene_mapa")
                    and e.get("tiene_pose") and e.get("nav2_activo")
                    and e.get("servidor_nav2"))

    def iniciar_exploracion(self):
        ok, _ = self._llamar(self.cli_iniciar)
        return ok

    def estado_explorador(self):
        """Ultima muestra del explorador, o None si el launch ha muerto o la muestra
        tiene mas de EDAD_MAX_ESTADO_S (el explorador publica a 1 Hz)."""
        proc = getattr(self, "_proc", None)
        if proc is None or proc.poll() is not None:
            return None
        with self._lock:
            e, t = self._estado, getattr(self, "_t_estado", None)
        if not e or t is None or time.monotonic() - t > EDAD_MAX_ESTADO_S:
            return None
        return dict(e)

    def bateria_v(self):
        return None

    def pedir_volver(self):
        return self._llamar(self.cli_volver)

    def cancelar(self):
        return self._llamar(self.cli_cancelar)

    def guardar_version(self, etiqueta, nota):
        antes = set(os.listdir(self.dir_versiones))
        codigo, msg = mv.save_version(self.dir_versiones, etiqueta, nota, self._runner,
                                      mode="simulacion")
        nuevas = sorted(d for d in set(os.listdir(self.dir_versiones)) - antes
                        if not d.startswith(".")
                        and os.path.isdir(os.path.join(self.dir_versiones, d)))
        if codigo not in (mv.OK, mv.PARCIAL) or not nuevas:
            return {"ok": False, "yaml": None, "grafo_ok": False, "ident": None,
                    "error": msg[:300]}
        ident = nuevas[-1]
        return {"ok": True, "ident": ident, "grafo_ok": codigo == mv.OK,
                "yaml": os.path.join(self.dir_versiones, ident, ident + ".yaml"),
                "error": None}

    def comparar(self, ref_yaml, nuevo_yaml):
        import comparar_mapas
        return comparar_mapas.comparar_rutas(ref_yaml, nuevo_yaml)

    def activar(self, ident):
        """En simulacion solo se anota en activo.txt dentro de --dir-versiones."""
        ruta = os.path.join(self.dir_versiones, "activo.txt")
        with open(ruta + ".tmp", "w", encoding="utf-8", newline="\n") as f:
            f.write(ident + "\n")
        os.replace(ruta + ".tmp", ruta)

    def parar(self):
        p = self._proc
        try:
            if p is not None and p.poll() is None:
                for sig, espera in ((signal.SIGINT, 30), (signal.SIGTERM, 8), (signal.SIGKILL, 3)):
                    try:
                        os.killpg(p.pid, sig)
                    except OSError:
                        break
                    fin = time.monotonic() + espera
                    while time.monotonic() < fin and p.poll() is None:
                        time.sleep(0.5)
                    if p.poll() is not None:
                        break
                # Restos del grupo (hijos que sobrevivan al lider)
                try:
                    os.killpg(p.pid, signal.SIGKILL)
                except OSError:
                    pass
        finally:
            try:
                self._ex.shutdown()
                self.node.destroy_node()
                self._rclpy.shutdown()
            except Exception:  # noqa: BLE001
                pass
