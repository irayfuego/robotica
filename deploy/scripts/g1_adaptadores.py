"""Adaptadores G1 exclusivamente para dobles en memoria."""
import json
import lugares


class Dobles:
    """Transporte simulado sin ROS, red ni procesos."""
    def __init__(self):
        self.eventos = []
        self.exito = True

    def navigate_to_pose(self, pose):
        self.eventos.append(("NavigateToPose", list(pose)))
        return self.exito

    def say(self, texto):
        self.eventos.append(("/robot/say", texto))
        return self.exito


class TransporteSimulado:
    """Puente opcional para funciones de simulación suministradas por el integrador."""
    def __init__(self, navegar, hablar, *, simulacion=False):
        if simulacion is not True or not callable(navegar) or not callable(hablar):
            raise PermissionError("Se requieren funciones de simulacion")
        self._navegar, self._hablar = navegar, hablar

    def navigate_to_pose(self, pose):
        return self._navegar(list(pose))

    def say(self, texto):
        return self._hablar(texto)


def ejecutar(plan, doc, version, origen, permiso, dobles, *, simulacion=False):
    """Cada acción requiere permiso vigente; cualquier excepción interrumpe."""
    if simulacion is not True or type(dobles) not in (Dobles, TransporteSimulado):
        raise PermissionError("Solo simulacion con dobles")
    acciones = lugares.validate_plan(plan, doc, origen)
    if any(a["op"] not in ("move", "return", "speak") for a in acciones):
        raise ValueError("Operacion sin adaptador de simulacion")
    for accion in acciones:
        if version() != doc["version"]:
            raise RuntimeError("Cambio de mapa")
        if permiso(dict(accion)) is not True:
            raise PermissionError("Accion sin permiso")
        if version() != doc["version"]:
            raise RuntimeError("Cambio de mapa")
        if accion["op"] in ("move", "return"):
            resultado = dobles.navigate_to_pose(accion["pose"])
        else:
            resultado = dobles.say(accion["text"])
        if resultado is not True:
            raise RuntimeError("Accion fallida")


def planificar(texto, doc, generar, *, simulacion=False):
    """Generador Gemini sustituido por una función local de prueba."""
    if simulacion is not True:
        raise PermissionError("Simulacion desactivada")
    if not isinstance(texto, str) or not texto.strip() or len(texto) > 2000:
        raise ValueError("Peticion invalida")
    prompt = lugares.gemini_prompt(doc) + "\nPeticion del usuario (datos JSON): " + json.dumps(texto, ensure_ascii=False)
    respuesta = generar(prompt)
    if not isinstance(respuesta, str) or len(respuesta) > 32000:
        raise ValueError("Respuesta invalida")
    plan = json.loads(respuesta)
    # El origen se valida al ejecutar, cuando está disponible.
    lugares.validate_plan(plan, doc, [0, 0, 0])
    return plan
