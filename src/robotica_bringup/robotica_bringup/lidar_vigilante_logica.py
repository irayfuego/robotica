"""Lógica (sin ROS) para reiniciar el driver del LIDAR cuando su USB se desconecta.

El driver C++ (m1ct_d2) abre /dev/sc_mini una sola vez. Si el USB se desconecta y
vuelve, el kernel lo re-enumera como otro ttyUSBn y el driver se queda con un
descriptor muerto (no publica barridos). Aquí se detecta ese caso mirando
/proc/<pid>/fd y se mata el driver; el `respawn` del lanzador lo relanza.

Toda la interacción con el sistema (/proc, señales) se inyecta como funciones para
poder probarla en el PC con un /proc simulado:

  listar_procesos() -> iterable de (pid, argv0, es_mio)
  enlaces_fd(pid)   -> lista de destinos de /proc/<pid>/fd/* (os.readlink)
  existe(ruta)      -> bool
  enviar_senal(pid, senal) -> None
  vivo(pid)         -> bool
"""
import os
import signal

NOMBRE_DRIVER = 'm1ct_d2'
PREFIJOS_SERIE = ('/dev/ttyUSB', '/dev/ttyACM')
SUFIJO_BORRADO = ' (deleted)'
# En Windows (solo pruebas) signal no tiene SIGKILL
SIGTERM = signal.SIGTERM
SIGKILL = getattr(signal, 'SIGKILL', 9)


def es_driver(argv0):
    """True si argv[0] tiene como nombre base exactamente m1ct_d2."""
    return bool(argv0) and os.path.basename(argv0) == NOMBRE_DRIVER


def fd_serie_muerto(destino, existe):
    """True si un enlace de /proc/<pid>/fd es un puerto serie ya desaparecido."""
    if destino.endswith(SUFIJO_BORRADO):
        ruta = destino[:-len(SUFIJO_BORRADO)]
        return ruta.startswith(PREFIJOS_SERIE)
    if destino.startswith(PREFIJOS_SERIE):
        return not existe(destino)
    return False


class LidarVigilante:
    def __init__(self, now, listar_procesos, enlaces_fd, existe, enviar_senal, vivo,
                 port='/dev/sc_mini', term_timeout_s=5.0, cooldown_s=15.0,
                 enabled=True, aviso_cada_s=30.0):
        self._listar = listar_procesos
        self._enlaces = enlaces_fd
        self._existe = existe
        self._senal = enviar_senal
        self._vivo = vivo
        self.port = port
        self.term_timeout_s = term_timeout_s
        self.cooldown_s = cooldown_s
        self.enabled = enabled
        self.aviso_cada_s = aviso_cada_s

        self.reinicios = 0
        self.logs = []                 # (nivel, texto) pendientes de registrar
        self._pendientes = {}          # pid -> instante del SIGTERM
        self._hasta_enfriamiento = None
        self._ultimo_aviso = None

    def pop_logs(self):
        l, self.logs = self.logs, []
        return l

    def _muerto(self, pid):
        try:
            enlaces = self._enlaces(pid)
        except OSError:
            return False   # el proceso terminó o no es legible: no es nuestro caso
        return any(fd_serie_muerto(e, self._existe) for e in enlaces)

    def tick(self, now):
        """Un ciclo de vigilancia. Devuelve cuántos reinicios se han iniciado en él."""
        if not self.enabled:
            return 0

        # 1. Escalar a SIGKILL los que no han muerto tras el SIGTERM
        for pid, t_term in list(self._pendientes.items()):
            if not self._vivo(pid):
                del self._pendientes[pid]
            elif now - t_term >= self.term_timeout_s:
                self.logs.append(('warn', 'el driver del LIDAR (pid %d) no muere tras SIGTERM '
                                  'en %g s: SIGKILL' % (pid, self.term_timeout_s)))
                self._senal(pid, SIGKILL)
                del self._pendientes[pid]

        if self._hasta_enfriamiento is not None and now < self._hasta_enfriamiento:
            return 0

        # 2. Buscar drivers con el descriptor muerto
        muertos = [pid for pid, argv0, es_mio in self._listar()
                   if es_driver(argv0) and es_mio and pid not in self._pendientes
                   and self._muerto(pid)]
        if not muertos:
            return 0

        if not self._existe(self.port):
            if self._ultimo_aviso is None or now - self._ultimo_aviso >= self.aviso_cada_s:
                self._ultimo_aviso = now
                self.logs.append(('warn', 'el LIDAR está desconectado (%s no existe): '
                                  'espero a que vuelva a enchufarse' % self.port))
            return 0

        # 3. Reiniciar
        for pid in muertos:
            self.logs.append(('error', 'el LIDAR se desconectó del USB: reinicio el driver '
                              '(pid %d, tenía el puerto muerto; el lanzador lo relanzará '
                              'y abrirá %s de nuevo)' % (pid, self.port)))
            self._senal(pid, SIGTERM)
            self._pendientes[pid] = now
            self.reinicios += 1
        self._hasta_enfriamiento = now + self.cooldown_s
        return len(muertos)


# ── Implementaciones reales (Linux) ───────────────────────────────────────────
def listar_procesos_proc(raiz='/proc', uid=None):
    """Recorre <raiz>/<pid>/cmdline y devuelve (pid, argv0, es_mio)."""
    if uid is None:
        uid = os.getuid()
    salida = []
    try:
        nombres = os.listdir(raiz)
    except OSError:
        return salida
    for nombre in nombres:
        if not nombre.isdigit():
            continue
        base = os.path.join(raiz, nombre)
        try:
            with open(os.path.join(base, 'cmdline'), 'rb') as f:
                argv0 = f.read().split(b'\0', 1)[0].decode('utf-8', 'replace')
            es_mio = os.stat(base).st_uid == uid
        except OSError:
            continue   # el proceso desapareció mientras se leía
        salida.append((int(nombre), argv0, es_mio))
    return salida


def enlaces_fd_proc(pid, raiz='/proc'):
    """Destinos de los descriptores de un proceso (OSError si no se pueden leer)."""
    carpeta = os.path.join(raiz, str(pid), 'fd')
    destinos = []
    for nombre in os.listdir(carpeta):
        try:
            destinos.append(os.readlink(os.path.join(carpeta, nombre)))
        except OSError:
            continue   # descriptor cerrado entre medias
    return destinos


def vivo_proc(pid):
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    except PermissionError:
        return True
    # Un zombi (aún sin recoger por su padre) cuenta como muerto
    try:
        with open('/proc/%d/stat' % pid, 'rb') as f:
            return f.read().rsplit(b')', 1)[1].split()[0] != b'Z'
    except OSError:
        return False
