"""Conversión ROS para simulación. Tipos y transporte se inyectan desde fuera."""
import math
import os


class RosSim:
    def __init__(self, Goal, String, enviar_y_esperar, publicar, confirmar_voz,
                 sello, *, simulacion=False, entorno=None):
        self.entorno = os.environ if entorno is None else entorno
        self.simulacion = simulacion
        self._comprobar()
        self.Goal, self.String = Goal, String
        self.enviar = enviar_y_esperar
        self.publicar = publicar
        self.confirmar_voz = confirmar_voz
        self.sello = sello

    def _comprobar(self):
        if (self.simulacion is not True or self.entorno.get("ROS_DOMAIN_ID") != "77"
                or self.entorno.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST"):
            raise PermissionError("Se requiere simulacion aislada en dominio 77 LOCALHOST")

    def navegar(self, pose):
        self._comprobar()
        if len(pose) != 3 or not all(type(v) in (int, float) and math.isfinite(v) for v in pose):
            raise ValueError("Pose invalida")
        x, y, yaw = pose
        goal = self.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.sello()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.position.z = 0.0
        goal.pose.pose.orientation.x = 0.0
        goal.pose.pose.orientation.y = 0.0
        goal.pose.pose.orientation.z = math.sin(yaw / 2)
        goal.pose.pose.orientation.w = math.cos(yaw / 2)
        # El transporte debe esperar resultado exitoso y limitar la espera.
        return self.enviar(goal) is True

    def hablar(self, texto):
        self._comprobar()
        if not isinstance(texto, str) or not texto.strip() or len(texto) > 500:
            raise ValueError("Texto invalido")
        msg = self.String()
        msg.data = texto
        # Publicar en /robot/say no confirma que se haya reproducido.
        self.publicar(msg)
        return self.confirmar_voz() is True
