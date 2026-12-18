"""Órdenes locales de misión. Sin ROS, red ni acceso a motores."""
import threading
import json
from urllib.request import build_opener, ProxyHandler, Request, HTTPRedirectHandler


class NoRedirect(HTTPRedirectHandler):
    def redirect_request(self, *args, **kwargs):
        return None


class MissionHTTP:
    def __init__(self):
        self.opener = build_opener(ProxyHandler({}), NoRedirect())

    def call(self, path, post=False):
        req = Request('http://127.0.0.1:18080' + path,
                      data=b'{}' if post else None,
                      headers={'Content-Type': 'application/json'})
        with self.opener.open(req, timeout=1.5) as response:
            if response.status != 200:
                raise ValueError('Respuesta inesperada')
            body = response.read(65536).decode('utf-8')
            if post:
                if body != 'solicitada':
                    raise ValueError('Solicitud rechazada')
                return {'ok': True}
            return json.loads(body)



# Estados en los que se puede pedir cancelar (como en el panel F4).
ACTIVOS = ("preparando", "arrancando", "explorando", "volviendo")


class MissionVoice:
    def __init__(self):
        self.lock = threading.Lock()
        self.http = MissionHTTP()
        self.pending_until = None
        self.last_state = None
        self.last_notice = None

    def request(self, order):
        paths = {'iniciar': '/mission-start', 'cancelar': '/mission-cancel'}
        result = self.http.call(paths[order], post=True)
        if not isinstance(result, dict) or result.get('ok') is False:
            raise ValueError('Solicitud rechazada')
        return result

    def get_status(self):
        return self.http.call('/mission')

    def command(self, text, now):
        """Recibe texto normalizado. None deja seguir al reconocedor habitual."""
        words = text.split()
        if words and words[0] == "robot":
            text = " ".join(words[1:])
        elif len(words) >= 2 and words[0] == "oye" and words[1] == "robot":
            text = " ".join(words[2:])
        with self.lock:
            if self.pending_until is not None and now >= self.pending_until:
                self.pending_until = None
            if text in ("para", "cancela la mision", "deten la mision"):
                if self.pending_until is not None:
                    self.pending_until = None
                    return None, "Confirmación cancelada."
                if self.last_state in ACTIVOS:
                    return "cancelar", "Solicito cancelar la misión."
                if text == "para":
                    return None     # sin misión: «para» sigue el flujo normal de voz
                return None, "No hay ninguna misión en curso."
            if self.pending_until is not None:
                self.pending_until = None
                if text in ("si", "si empieza", "confirmo"):
                    return "iniciar", "Solicito iniciar la exploración."
                return None, "Confirmación cancelada."
            if text in ("explora la casa actualiza el mapa y vuelve cuando termines",
                        "explora la casa", "inicia la exploracion"):
                if self.last_state in ("preparando", "arrancando", "explorando",
                                       "volviendo", "guardando", "comparando"):
                    return None, "Ya hay una misión en curso."
                self.pending_until = now + 20
                return None, "¿Empiezo a explorar? Di sí."
        return None

    def status(self, data, now):
        if not isinstance(data, dict):
            return None
        state = data.get("estado")
        messages = {
            "explorando": "Empiezo a explorar.",
            "volviendo": "Vuelvo al punto de partida.",
            "guardando": "Guardo el mapa.",
            "terminada": "He terminado la misión.",
            "cancelada": "La misión se ha cancelado.",
            "fallida": "La misión ha fallado. Necesito ayuda.",
        }
        if not isinstance(state, str) or state not in messages and state not in (
                "preparando", "arrancando", "comparando"):
            return None
        with self.lock:
            old = self.last_state
            self.last_state = state
            if state != old:
                self.last_notice = now
                return messages.get(state)
            if state == "explorando" and self.last_notice is not None and now - self.last_notice >= 120:
                self.last_notice = now
                return "Sigo explorando."
        return None
