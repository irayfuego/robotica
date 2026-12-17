#!/usr/bin/env python3
"""
differential_kinematics.py
Cinemática de una base DIFERENCIAL de 2 ruedas motrices (2WD) + rueda loca.

Marco del robot: +X hacia los ojos (el frente), +Y a la izquierda, giro
positivo antihorario visto desde arriba. Las dos ruedas motrices son las
TRASERAS (mirando hacia los ojos) y delante va una rueda loca.

Hipótesis de canales (a confirmar con las ruedas en el aire): el chasis está
montado girado 180° y el cableado 4WD validado, en el marco de los ojos, es
    delantera-izq = M4, delantera-der = M3, trasera-izq = M2, trasera-der = M1
y las consignas que hacen avanzar el robot son M1+, M2-, M3+, M4-. De ahí:
    rueda trasera izquierda = M2 con signo -1
    rueda trasera derecha   = M1 con signo +1
Con esos canales y signos las consignas ya están en el marco de los ojos, por
lo que en 2WD body_reversed debe ser false. Los canales delanteros (M3, M4) van
desconectados y reciben 0.0 explícito.

Se devuelven SIEMPRE los 4 canales en orden 1..4, igual que MecanumKinematics,
para que MotorGuard y set_motor_speed no cambien.
"""

import math


def _positivo(valor) -> bool:
    return (isinstance(valor, (int, float)) and not isinstance(valor, bool)
            and math.isfinite(valor) and valor > 0)


def _canal(nombre, par):
    try:
        motor_id, signo = par
    except (TypeError, ValueError):
        raise ValueError(f'{nombre} debe ser (id, signo)')
    if isinstance(motor_id, bool) or not isinstance(motor_id, int) or not 1 <= motor_id <= 4:
        raise ValueError(f'{nombre}: el id de motor debe ser un entero de 1 a 4')
    if isinstance(signo, bool) or not isinstance(signo, (int, float)) or signo not in (-1, 1):
        raise ValueError(f'{nombre}: el signo debe ser -1 o 1')
    return motor_id, int(signo)


class DifferentialKinematics:
    """
    Parámetros:
        track_width  : vía entre las dos ruedas motrices (m)
        wheel_radius : radio de rueda (m)
        rps_calib    : factor de calibración del firmware (como en Mecanum)
        left_motor   : (id, signo) de la rueda izquierda
        right_motor  : (id, signo) de la rueda derecha
    """

    # Misma interfaz que MecanumKinematics: sin movimiento lateral.
    mecanum = False

    def __init__(self, track_width: float, wheel_radius: float, rps_calib: float,
                 left_motor=(2, -1), right_motor=(1, 1)):
        for nombre, valor in (('track_width', track_width),
                              ('wheel_radius', wheel_radius),
                              ('rps_calib', rps_calib)):
            if not _positivo(valor):
                raise ValueError(f'{nombre} debe ser positivo y finito')
        self.left_id, self.left_sign = _canal('left_motor', left_motor)
        self.right_id, self.right_sign = _canal('right_motor', right_motor)
        if self.left_id == self.right_id:
            raise ValueError('left_motor y right_motor deben usar canales distintos')
        self.track_width = track_width
        self.wheel_radius = wheel_radius
        self.rps_calib = rps_calib
        self._circ = 2.0 * math.pi * wheel_radius

    def cmd_vel_to_motor_rps(self, vx: float, vy: float,
                             wz: float) -> list[tuple[int, float]]:
        """(vx, vy, wz) -> [(1, rps), (2, rps), (3, rps), (4, rps)]. vy se ignora."""
        mitad = wz * self.track_width / 2.0
        v_izq = vx - mitad
        v_der = vx + mitad
        k = self.rps_calib / self._circ
        rps = {1: 0.0, 2: 0.0, 3: 0.0, 4: 0.0}
        rps[self.left_id] = self.left_sign * v_izq * k
        rps[self.right_id] = self.right_sign * v_der * k
        return [(motor_id, rps[motor_id]) for motor_id in (1, 2, 3, 4)]

    def motor_rps_to_cmd_vel(self, rps: list[float]) -> tuple[float, float, float]:
        """Inversa: lista de 4 rps (por id 1..4) -> (vx, 0.0, wz)."""
        k = self._circ / self.rps_calib
        v_izq = self.left_sign * rps[self.left_id - 1] * k
        v_der = self.right_sign * rps[self.right_id - 1] * k
        return (v_izq + v_der) / 2.0, 0.0, (v_der - v_izq) / self.track_width
