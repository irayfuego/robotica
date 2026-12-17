"""Lógica pura (sin ROS) para apagar el LIDAR en reposo y encenderlo con actividad.

El tiempo se inyecta (`now`, segundos monótonos) para poder probarla en el PC.
Órdenes al driver por /lidar_status: 2 = parar el LIDAR, 1 = arrancarlo.
"""

GIRANDO = 'girando'
PARANDO = 'parando'
EN_REPOSO = 'en_reposo'
ARRANCANDO = 'arrancando'

ORDEN_ARRANCAR = 1
ORDEN_PARAR = 2

MAX_INTENTOS_PARADA = 3

# action_msgs/msg/GoalStatus: ACCEPTED, EXECUTING, CANCELING
ESTADOS_META_ACTIVA = (1, 2, 3)


def hay_movimiento(valores):
    """True si alguna componente de una velocidad (cmd_vel) es distinta de 0."""
    return any(v != 0.0 for v in valores)


def meta_activa(estados):
    """True si algún goal de un GoalStatusArray está aceptado, ejecutándose o cancelándose."""
    return any(e in ESTADOS_META_ACTIVA for e in estados)


class DetectorJoy:
    """Decide si un mensaje Joy indica uso del mando.

    Actividad = algún botón pulsado (también mantenido) o algún eje que cambia más
    de `umbral` respecto a su último valor. No se usa el valor absoluto del eje:
    los gatillos pueden reposar en +-1.
    """

    def __init__(self, umbral=0.3):
        self.umbral = umbral
        self._ejes_previos = None

    def procesar(self, botones, ejes):
        activo = any(b != 0 for b in botones)
        previos = self._ejes_previos
        if previos is not None and len(previos) == len(ejes):
            if any(abs(a - p) > self.umbral for a, p in zip(ejes, previos)):
                activo = True
        self._ejes_previos = list(ejes)
        return activo


class LidarReposo:
    def __init__(self, now, enabled=True, idle_timeout_s=300.0,
                 sleep_check_s=3.0, wake_check_s=5.0):
        self.enabled = enabled
        self.idle_timeout_s = idle_timeout_s
        self.sleep_check_s = sleep_check_s
        self.wake_check_s = wake_check_s

        self.estado = GIRANDO
        self.cambios = []   # (estado, motivo) pendientes de registrar/publicar
        self.avisos = []    # textos de aviso pendientes de registrar

        self._ultima_actividad = now
        self._ultimo_barrido = None
        self._ocupado = False
        self._mantener = False
        self._motivo_despertar = None
        self._t_orden = now
        self._intentos = 0

    # ── Eventos de entrada ────────────────────────────────────────────────
    def actividad(self, now, motivo='actividad'):
        self._ultima_actividad = now
        if self._motivo_despertar is None:
            self._motivo_despertar = motivo

    def ocupado(self, now, flag):
        self._ocupado = bool(flag)
        if flag:
            self._ultima_actividad = now

    def mantener(self, flag):
        self._mantener = bool(flag)

    def barrido(self, now):
        self._ultimo_barrido = now
        if self.estado == ARRANCANDO:
            self._ultima_actividad = now
            self._cambiar(GIRANDO, 'llegan barridos')
        elif self.estado == EN_REPOSO:
            self._ultima_actividad = now
            self.avisos.append('barrido inesperado con el LIDAR en reposo')
            self._cambiar(GIRANDO, 'barrido inesperado')

    def pop_cambios(self):
        c, self.cambios = self.cambios, []
        return c

    def pop_avisos(self):
        a, self.avisos = self.avisos, []
        return a

    # ── Reloj ─────────────────────────────────────────────────────────────
    def tick(self, now):
        """Devuelve (lista de órdenes a publicar, estado nuevo)."""
        ordenes = []
        if self._ocupado or self._mantener:
            self._ultima_actividad = now
        motivo_despertar = self._motivo_despertar
        self._motivo_despertar = None
        if self._ocupado:
            motivo_despertar = motivo_despertar or 'Nav2 con meta en curso'
        elif self._mantener:
            motivo_despertar = motivo_despertar or 'petición de mantener encendido'
        if not self.enabled:
            motivo_despertar = motivo_despertar or 'ahorro desactivado'

        quiere_despierto = (self._ocupado or self._mantener or not self.enabled
                            or motivo_despertar is not None)

        if self.estado == GIRANDO:
            if (self.enabled and not self._ocupado and not self._mantener
                    and now - self._ultima_actividad >= self.idle_timeout_s):
                ordenes.append(ORDEN_PARAR)
                self._t_orden = now
                self._intentos = 1
                self._cambiar(PARANDO, 'LIDAR en reposo tras %g s sin actividad'
                              % self.idle_timeout_s)

        elif self.estado in (PARANDO, EN_REPOSO):
            if quiere_despierto:
                ordenes.append(ORDEN_ARRANCAR)
                self._t_orden = now
                self._intentos = 1
                self._cambiar(ARRANCANDO, 'LIDAR arrancando: %s' % motivo_despertar)
            elif self.estado == PARANDO and now - self._t_orden >= self.sleep_check_s:
                siguen = (self._ultimo_barrido is not None
                          and self._ultimo_barrido > self._t_orden + self.sleep_check_s / 2)
                if not siguen:
                    self._cambiar(EN_REPOSO, 'no llegan barridos')
                elif self._intentos < MAX_INTENTOS_PARADA:
                    self._intentos += 1
                    self._t_orden = now
                    ordenes.append(ORDEN_PARAR)
                    self.avisos.append('el LIDAR sigue enviando barridos; reenvío la '
                                       'parada (intento %d)' % self._intentos)
                else:
                    self.avisos.append('el LIDAR no obedece la parada tras %d intentos; '
                                       'se deja girando' % MAX_INTENTOS_PARADA)
                    self._ultima_actividad = now
                    self._cambiar(GIRANDO, 'parada sin efecto')

        elif self.estado == ARRANCANDO:
            if now - self._t_orden >= self.wake_check_s:
                self._intentos += 1
                self._t_orden = now
                ordenes.append(ORDEN_ARRANCAR)
                # Primeros avisos siempre; después uno de cada 12 (~1 min) para no inundar.
                if self._intentos <= 4 or self._intentos % 12 == 0:
                    self.avisos.append('el LIDAR no arranca; reenvío el arranque '
                                       '(intento %d)' % self._intentos)

        return ordenes, self.estado

    def _cambiar(self, estado, motivo):
        self.estado = estado
        self.cambios.append((estado, motivo))
