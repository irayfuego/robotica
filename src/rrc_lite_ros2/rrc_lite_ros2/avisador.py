"""Aviso acústico fijo, sin acceso al control de tracción."""
import time


class Avisador:
    def __init__(self, board, reloj=time.monotonic):
        self.board = board
        self.reloj = reloj
        self.proximo = float("-inf")

    def avisar(self):
        ahora = self.reloj()
        if ahora < self.proximo:
            return False, "Aviso demasiado reciente"
        self.proximo = ahora + 2.0
        try:
            self.board.set_buzzer(1800, 0.10, 0.10, 2)
        except Exception as exc:
            return False, "Error de escritura: " + str(exc)
        return True, "Petición enviada a la placa"
