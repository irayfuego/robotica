"""
conexion_placa.py
Apertura de la placa RRC tolerante al orden de encendido. Python puro, sin ROS.

Si la Pi arranca con la placa apagada, el puerto no existe: en vez de morir, el
nodo espera a que aparezca. Justo al aparecer, udev tarda un instante en dar los
permisos del grupo dialout, así que los primeros intentos pueden fallar: se
reintenta unas cuantas veces antes de rendirse.
"""
import os
import time


def abrir_placa(device, baudrate, log, fabrica, existe=os.path.exists,
                dormir=time.sleep, reintentos=10, aviso_cada_s=30):
    """Devuelve fabrica(device, baudrate) cuando se pueda abrir.

    Espera sin límite mientras el dispositivo no exista; si existe pero falla al
    abrir, reintenta `reintentos` veces (1 s entre intentos) y luego relanza.
    """
    esperando_s = None
    fallos = 0
    while True:
        try:
            return fabrica(device, baudrate)
        except Exception as e:
            if not existe(device):
                if esperando_s is None:
                    log.warning(f'No está {device}: espero a que se encienda la placa RRC')
                    esperando_s = 0
                elif esperando_s % aviso_cada_s == 0:
                    log.warning(f'Sigo esperando a la placa en {device} ({esperando_s} s)')
                esperando_s += 1
                dormir(1.0)
                continue
            fallos += 1
            if fallos > reintentos:
                raise
            log.warning(f'No se pudo abrir {device} ({e}); reintento {fallos}/{reintentos}')
            dormir(1.0)
