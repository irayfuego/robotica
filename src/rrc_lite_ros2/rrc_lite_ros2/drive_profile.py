"""
drive_profile.py
Perfil de tracción del robot (4WD skid-steer o 2WD diferencial). Python puro,
sin ROS, para poder usarlo desde los launch y desde las pruebas.
"""

DRIVES = ('4wd', '2wd')

# En 2WD base_footprint pasa al punto medio del eje trasero (el centro de giro de
# una diferencial) y base_link (con el LIDAR, que está en x=0 de base_link) queda
# delante, a esta distancia. Valor PROVISIONAL = mitad de la batalla 4WD
# (0,148/2): hay que MEDIR la distancia horizontal del eje trasero al centro del
# LIDAR y ajustarlo.
BASE_LINK_X_2WD = 0.074


def check_drive(drive):
    """Devuelve la tracción si es válida; ValueError si no."""
    if drive not in DRIVES:
        raise ValueError(f"drive_mode '{drive}' no válido; use uno de {DRIVES}")
    return drive


def base_link_x(drive):
    """Desplazamiento en X de base_link respecto a base_footprint (m)."""
    return BASE_LINK_X_2WD if check_drive(drive) == '2wd' else 0.0


def check_2wd_frame(body_reversed, mecanum):
    """En 2WD los canales y signos ya van en el marco de los ojos."""
    if body_reversed:
        raise ValueError('En 2WD body_reversed debe ser false: los canales y signos '
                         'ya están en el marco de los ojos')
    if mecanum:
        raise ValueError('En 2WD mecanum_wheels debe ser false')
