"""Estimador del sesgo (bias) del giroscopio, en Python puro (sin ROS).

Trabaja en las unidades crudas de la placa (grados/s). Se alimenta con cada
muestra del IMU junto con su instante (s, reloj monotónico) y si hay una orden
de movimiento activa.

Fases:
  1. Calentamiento: se descartan las primeras `warmup_s` muestras (el QMI8658
     tarda 1-2 s en dar lecturas fiables tras abrir el puerto).
  2. Estimación inicial: se promedia durante `init_s` con el robot quieto.
  3. Refinado continuo: media móvil exponencial (constante de tiempo `tau_s`)
     solo con el robot quieto desde hace `still_s` y la muestra a menos de
     `max_dev_dps` del sesgo actual en los tres ejes.
Hasta que existe la estimación inicial, el sesgo es 0. Con `auto=False` el
sesgo es siempre 0 (comportamiento antiguo).
"""
import math


class GyroBias:
    def __init__(self, auto=True, warmup_s=2.0, init_s=3.0, still_s=1.0,
                 max_dev_dps=1.0, tau_s=20.0):
        self.auto = bool(auto)
        self.warmup_s = float(warmup_s)
        self.init_s = float(init_s)
        self.still_s = float(still_s)
        self.max_dev = float(max_dev_dps)
        self.tau_s = float(tau_s)

        self.bias = (0.0, 0.0, 0.0)
        self.initialized = False

        self._t0 = None            # instante de la primera muestra
        self._last_t = None        # instante de la muestra anterior
        self._last_move = None     # último instante con orden no nula
        self._win_start = None     # inicio de la ventana de promediado inicial
        self._sum = [0.0, 0.0, 0.0]
        self._n = 0

    def _restart_window(self):
        self._win_start = None
        self._sum = [0.0, 0.0, 0.0]
        self._n = 0

    def update(self, t, g, moving):
        """Procesa una muestra. Devuelve True justo al fijar la estimación
        inicial. `g` = (gx, gy, gz) en °/s, `moving` = hay orden vx/vy/wz != 0."""
        if not self.auto:
            return False
        prev_t = self._last_t
        self._last_t = t
        if self._t0 is None:
            self._t0 = t
            self._last_move = t
        if moving:
            self._last_move = t
            if not self.initialized:
                self._restart_window()
            return False
        if t - self._t0 < self.warmup_s:
            return False
        if t - self._last_move < self.still_s:
            if not self.initialized:
                self._restart_window()
            return False

        if not self.initialized:
            return self._accumulate_init(t, g)

        # Refinado: rechaza muestras lejos del sesgo (robot girado a mano)
        if any(abs(g[i] - self.bias[i]) >= self.max_dev for i in range(3)):
            return False
        dt = 0.0 if prev_t is None else min(max(t - prev_t, 0.0), 1.0)
        alpha = 1.0 - math.exp(-dt / self.tau_s)
        self.bias = tuple(self.bias[i] + alpha * (g[i] - self.bias[i])
                          for i in range(3))
        return False

    def _accumulate_init(self, t, g):
        if self._n >= 10:
            mean = [s / self._n for s in self._sum]
            if any(abs(g[i] - mean[i]) >= self.max_dev for i in range(3)):
                self._restart_window()
        if self._win_start is None:
            self._win_start = t
        for i in range(3):
            self._sum[i] += g[i]
        self._n += 1
        if t - self._win_start >= self.init_s and self._n > 0:
            self.bias = tuple(s / self._n for s in self._sum)
            self.initialized = True
            return True
        return False
