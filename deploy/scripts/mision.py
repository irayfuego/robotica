#!/usr/bin/env python3
"""Gestor de la mision «explora la casa, actualiza el mapa y vuelve» (solo biblioteca estandar).

La mision es una maquina de estados que avanza con paso() SIN bloquear; todo lo que toca el
mundo (ROS, reloj, ficheros de mapas) va detras de un adaptador `Plataforma`, de modo que la
logica se prueba sin ROS con un adaptador y un reloj falsos.

Estados:  preparando -> arrancando -> explorando -> volviendo -> guardando -> comparando
          -> terminada | cancelada | fallida   (los tres ultimos son finales)

Reglas de seguridad:
  * Si comprobar_previas() devuelve problemas, no se arranca nada (fallida).
  * Una version de un mapa PARCIAL (fallo, cancelacion, tiempo agotado) NUNCA se activa.
  * Solo se activa si el comparador dice PASA, la version tiene grafo y la
    configuracion tiene auto_activar.
    Si no, la version queda «pendiente de revision».
  * parar() se llama una sola vez al final, pase lo que pase (incluida una excepcion).
  * No se guarda texto de voz ni datos personales: solo estados, numeros y rutas de ficheros.

Uso (simulacion, dominio 77):
  python3 mision.py --sim --mundo M.yaml --ref REF.yaml --dir-versiones DIR [--grafo PREFIJO]
                    [--tiempo-max S] [--auto-activar]
"""
import argparse
import json
import os
import signal
import sys
import time
from dataclasses import dataclass

# Estados
PREPARANDO = "preparando"
ARRANCANDO = "arrancando"
EXPLORANDO = "explorando"
VOLVIENDO = "volviendo"
GUARDANDO = "guardando"
COMPARANDO = "comparando"
TERMINADA = "terminada"
CANCELADA = "cancelada"
FALLIDA = "fallida"
FINALES = (TERMINADA, CANCELADA, FALLIDA)

# Estados del explorador (explorador_logica.py)
EXP_TERMINADO = "terminado"
EXP_FALLO = "fallo"
EXP_CANCELADO = "cancelado"
EXP_VOLVIENDO = "volviendo"

RUTA_ESTADO_DEFECTO = os.path.join("~", ".local", "state", "robot", "mision.json")

# Claves permitidas en el registro JSONL (ni voz ni datos personales).
CLAVES_EVENTO = frozenset({
    "t", "t_mono", "evento", "estado", "motivo", "metas_ok", "distancia_m", "tiempo_s",
    "ident", "yaml", "veredicto", "bateria_v", "ok", "parcial", "activada",
    "intento", "error",
})


@dataclass
class ConfigMision:
    tiempo_max_s: float = 1800.0
    margen_regreso_s: float = 300.0
    bateria_min_v: float = 7.0
    ref_yaml: str = None
    auto_activar: bool = False
    timeout_arranque_s: float = 180.0
    etiqueta: str = "exploracion"
    ruta_estado: str = RUTA_ESTADO_DEFECTO
    silencio_max_s: float = 10.0   # sin estado del explorador: la mision falla
    intentos_acuse: int = 3        # peticiones sin acuse antes de escalar


class Plataforma:
    """Adaptador con todo lo que la mision necesita del exterior."""

    def ahora(self):
        raise NotImplementedError

    def comprobar_previas(self):
        """-> lista de problemas que impiden empezar (vacia si todo bien)."""
        raise NotImplementedError

    def arrancar(self, grafo_ref):
        raise NotImplementedError

    def listo(self):
        raise NotImplementedError

    def iniciar_exploracion(self):
        raise NotImplementedError

    def estado_explorador(self):
        """-> dict del explorador (estado, motivo, metas_ok, ...) o None si no hay dato."""
        raise NotImplementedError

    def bateria_v(self):
        raise NotImplementedError

    def pedir_volver(self):
        """-> (ok, mensaje). Solo cuenta como hecho con acuse explicito."""
        raise NotImplementedError

    def cancelar(self):
        """-> (ok, mensaje). Solo cuenta como hecho con acuse explicito."""
        raise NotImplementedError

    def guardar_version(self, etiqueta, nota):
        """-> dict con al menos ok, yaml, grafo_ok, ident, error."""
        raise NotImplementedError

    def comparar(self, ref_yaml, nuevo_yaml):
        """-> dict {'veredicto', 'motivos', 'metricas'}."""
        raise NotImplementedError

    def activar(self, ident):
        raise NotImplementedError

    def parar(self):
        raise NotImplementedError


class AdaptadorReal(Plataforma):
    """Modo real: bloqueado a proposito hasta las pruebas supervisadas con Victor."""

    def comprobar_previas(self):
        return ["modo real bloqueado hasta las pruebas supervisadas C3/D4"]

    def ahora(self):
        return time.time()

    def parar(self):
        pass


def _acuse(r):
    """Normaliza la respuesta de pedir_volver/cancelar. Sin respuesta no hay acuse."""
    if r is True:
        return True, ""
    if isinstance(r, (tuple, list)) and r:
        return bool(r[0]), str(r[1]) if len(r) > 1 and r[1] is not None else ""
    return False, "sin acuse"


def _num(x):
    return x if isinstance(x, (int, float)) and not isinstance(x, bool) else None


class Mision:
    def __init__(self, plataforma, config=None, grafo_ref=None):
        self.p = plataforma
        self.cfg = config or ConfigMision()
        self.grafo_ref = grafo_ref
        self.ruta = os.path.expanduser(self.cfg.ruta_estado)
        self.ruta_log = os.path.splitext(self.ruta)[0] + ".jsonl"
        self.estado = PREPARANDO
        self.motivo = ""
        self.progreso = {"metas_ok": 0, "distancia_m": 0.0, "tiempo_s": 0.0}
        self.version = None          # {'ident','yaml','grafo_ok','parcial'}
        self.veredicto = None
        self.motivos_comparacion = []
        self.activada = False
        self.pendiente_revision = False
        self.recuperada = False      # se encontro una mision a medias de un arranque anterior
        self._t_inicio = None        # inicio de arranque
        self._t_explorar = None      # inicio de la exploracion
        self._volver_pedido = False
        self._cancelar = False
        self._parado = False
        self._bateria_v = None       # ultimo valor leido
        self._t_persistido = None    # reloj del adaptador en la ultima escritura periodica
        self._bat_log = None         # (t, v) del ultimo evento de bateria
        self._bat_bajo = False
        self._causa_parcial = None   # (estado_final, motivo) si hay que guardar versión parcial
        self._fallos_volver = 0
        self._fallos_cancelar = 0
        self._t_ultimo_estado = None # reloj del adaptador de la ultima muestra del explorador
        self._recuperar_reinicio()
        self._persistir()

    # ------------------------------------------------------------- persistencia
    def _leer_previo(self):
        try:
            with open(self.ruta, encoding="utf-8") as f:
                d = json.load(f)
            return d if isinstance(d, dict) else None
        except (OSError, ValueError):
            return None

    def _recuperar_reinicio(self):
        d = self._leer_previo()
        if d and d.get("estado") not in FINALES and d.get("estado") is not None:
            d["estado"] = FALLIDA
            d["motivo"] = "reinicio"
            d["activada"] = False
            d["pendiente_revision"] = False
            self._escribir_json(d)
            try:
                previo = os.path.splitext(self.ruta)[0] + ".interrumpida.json"
                with open(previo, "w", encoding="utf-8", newline="\n") as f:
                    json.dump(d, f, ensure_ascii=False)
            except OSError:
                pass
            self._evento("recuperacion", estado=FALLIDA, motivo="reinicio")
            self.recuperada = True

    def _dict_estado(self):
        return {
            "estado": self.estado,
            "motivo": self.motivo,
            "progreso": dict(self.progreso),
            "version": self.version,
            "veredicto": self.veredicto,
            "motivos_comparacion": list(self.motivos_comparacion),
            "activada": self.activada,
            "pendiente_revision": self.pendiente_revision,
            "etiqueta": self.cfg.etiqueta,
            "bateria_v": self._bateria_v,
            "t": time.time(),                  # hora de pared (epoch), para mostrar
            "t_mono": self.p_ahora_seguro(),   # reloj del adaptador (plazos)
        }

    def p_ahora_seguro(self):
        try:
            return float(self.p.ahora())
        except Exception:  # noqa: BLE001
            return time.time()

    def _escribir_json(self, obj):
        os.makedirs(os.path.dirname(self.ruta) or ".", exist_ok=True)
        tmp = self.ruta + ".tmp"
        with open(tmp, "w", encoding="utf-8", newline="\n") as f:
            json.dump(obj, f, ensure_ascii=False, indent=1)
            f.write("\n")
            f.flush()
            try:
                os.fsync(f.fileno())
            except OSError:
                pass
        os.replace(tmp, self.ruta)

    def _persistir(self):
        try:
            self._escribir_json(self._dict_estado())
        except OSError:
            pass     # el estado en disco es informativo: no tumbar la mision

    def _evento(self, evento, **kw):
        reg = {"t": time.time(), "evento": evento}
        reg.update({k: v for k, v in kw.items() if k in CLAVES_EVENTO})
        try:
            os.makedirs(os.path.dirname(self.ruta_log) or ".", exist_ok=True)
            with open(self.ruta_log, "a", encoding="utf-8", newline="\n") as f:
                f.write(json.dumps(reg, ensure_ascii=False) + "\n")
        except OSError:
            pass

    # ------------------------------------------------------------- utilidades
    @property
    def final(self):
        return self.estado in FINALES

    def _ir(self, estado, motivo=""):
        if estado != self.estado or motivo != self.motivo:
            self._evento("estado", estado=estado, motivo=motivo)
        self.estado, self.motivo = estado, motivo
        self._persistir()

    def _terminar(self, estado, motivo=""):
        """Estado final: para siempre el adaptador, una sola vez."""
        if not self._parado:
            self._parado = True
            try:
                self.p.parar()
            except Exception as e:  # noqa: BLE001
                if estado != FALLIDA:
                    estado, motivo = FALLIDA, "error al parar: %s" % _txt(e)
        self._ir(estado, motivo)

    def _fallar(self, motivo):
        self._terminar(FALLIDA, motivo)

    def cancelar(self):
        """Peticion del usuario; se atiende en el siguiente paso()."""
        self._cancelar = True

    def _leer_progreso(self, est):
        for k in ("metas_ok", "distancia_m", "tiempo_s"):
            v = _num(est.get(k))
            if v is not None:
                self.progreso[k] = v

    # ------------------------------------------------------------- paso
    def paso(self):
        """Avanza la mision un paso sin bloquear. -> estado actual."""
        if self.final:
            return self.estado
        try:
            self._paso()
        except Exception as e:  # noqa: BLE001
            self._fallar("excepcion del adaptador: %s" % _txt(e))
        return self.estado

    def _paso(self):
        e = self.estado
        if e == PREPARANDO:
            return self._preparar()
        if self._cancelar and e in (ARRANCANDO,):
            self._terminar(CANCELADA, "cancelada por el usuario")
            return None
        if e == ARRANCANDO:
            return self._arrancando()
        if e in (EXPLORANDO, VOLVIENDO):
            return self._en_ruta()
        if e == GUARDANDO:
            return self._guardar()
        if e == COMPARANDO:
            return self._comparar()
        return None

    def _preparar(self):
        if self._cancelar:
            return self._terminar(CANCELADA, "cancelada por el usuario")
        problemas = list(self.p.comprobar_previas() or [])
        if problemas:
            return self._terminar(FALLIDA, "previas: " + "; ".join(problemas))
        self._t_inicio = self.p.ahora()
        self.p.arrancar(self.grafo_ref)
        self._ir(ARRANCANDO)

    def _arrancando(self):
        if self.p.listo():
            if self.p.iniciar_exploracion():
                self._t_explorar = self.p.ahora()
                self._t_ultimo_estado = self._t_explorar
                return self._ir(EXPLORANDO)
        if self.p.ahora() - self._t_inicio > self.cfg.timeout_arranque_s:
            return self._fallar("timeout de arranque (%gs)" % self.cfg.timeout_arranque_s)
        return None

    def _pedir_volver(self, motivo):
        """Solo pasa a VOLVIENDO con acuse del explorador; si no, reintenta y escala."""
        if self._volver_pedido:
            return None
        ok, msg = _acuse(self.p.pedir_volver())
        if not ok:
            self._fallos_volver += 1
            self._evento("pedir_volver_fallido", motivo=motivo, intento=self._fallos_volver,
                         error=msg[:200])
            if self._fallos_volver >= self.cfg.intentos_acuse:
                return self._cancelar_explorador(
                    FALLIDA, "el explorador no acepta volver (%s)" % (msg or "sin acuse"))
            return None
        self._volver_pedido = True
        self._evento("pedir_volver", motivo=motivo)
        self.motivo = motivo
        if self.estado == EXPLORANDO:
            self._ir(VOLVIENDO, motivo)
        return None

    def _cancelar_explorador(self, estado_final, motivo):
        """Cancela la exploracion. Con acuse guarda una version parcial; sin acuse
        reintenta y, agotados los intentos, para todo sin guardar (no hay garantia
        de que el robot este quieto mientras se guarda)."""
        ok, msg = _acuse(self.p.cancelar())
        if ok:
            self._causa_parcial = (estado_final, motivo)
            return self._ir(GUARDANDO, motivo)
        self._fallos_cancelar += 1
        self._evento("cancelar_fallido", motivo=motivo, intento=self._fallos_cancelar,
                     error=msg[:200])
        if self._fallos_cancelar >= self.cfg.intentos_acuse:
            return self._terminar(FALLIDA, "%s; el explorador no confirma la cancelacion "
                                           "(%s): parada forzada, sin version"
                                  % (motivo, msg or "sin acuse"))
        return None

    def _en_ruta(self):
        est = self.p.estado_explorador()
        ahora = self.p.ahora()
        if est:
            self._t_ultimo_estado = ahora
        est = est or {}
        antes = (self.progreso["metas_ok"], self.progreso["distancia_m"])
        self._leer_progreso(est)
        exp = est.get("estado")
        transcurrido = ahora - self._t_explorar
        # Refresco del JSON para el panel: al cambiar metas/distancia y como mucho cada 2 s.
        if (antes != (self.progreso["metas_ok"], self.progreso["distancia_m"])
                or self._t_persistido is None or ahora - self._t_persistido >= 2.0):
            self._t_persistido = ahora
            self._persistir()

        if self._cancelar:
            return self._cancelar_explorador(CANCELADA, "cancelada por el usuario")
        # Explorador mudo (proceso muerto o estado caducado): no esperar al limite global.
        silencio = ahora - (self._t_ultimo_estado if self._t_ultimo_estado is not None
                            else self._t_explorar)
        if silencio > self.cfg.silencio_max_s:
            return self._cancelar_explorador(
                FALLIDA, "sin estado del explorador durante %.0f s" % silencio)
        if exp == EXP_TERMINADO:
            self._causa_parcial = None
            return self._ir(GUARDANDO, self.motivo)
        if exp == EXP_FALLO:
            motivo = "explorador: " + str(est.get("motivo") or "fallo")
            self._causa_parcial = (FALLIDA, motivo)
            return self._ir(GUARDANDO, motivo)
        if exp == EXP_CANCELADO:
            self._causa_parcial = (CANCELADA, "explorador cancelado")
            return self._ir(GUARDANDO, "explorador cancelado")
        if exp == EXP_VOLVIENDO and self.estado == EXPLORANDO:
            self._ir(VOLVIENDO, est.get("motivo") or "el explorador vuelve")

        # Limite duro: el regreso no acaba a tiempo.
        if transcurrido > self.cfg.tiempo_max_s + self.cfg.margen_regreso_s:
            return self._cancelar_explorador(FALLIDA, "tiempo agotado sin completar el regreso")
        if not self._volver_pedido:
            if transcurrido >= self.cfg.tiempo_max_s - self.cfg.margen_regreso_s:
                return self._pedir_volver("limite de tiempo")
            b = _num(self.p.bateria_v())
            if b is not None:
                self._bateria_v = b
                bajo = b < self.cfg.bateria_min_v
                if (self._bat_log is None or ahora - self._bat_log[0] >= 30.0
                        or abs(b - self._bat_log[1]) > 0.05 or (bajo and not self._bat_bajo)):
                    self._bat_log = (ahora, b)
                    self._evento("bateria", bateria_v=b)
                self._bat_bajo = bajo
                if bajo:
                    return self._pedir_volver("bateria baja")
        return None

    def _guardar(self):
        parcial = self._causa_parcial is not None
        nota = "parcial: %s" % self._causa_parcial[1] if parcial else (
            "exploracion completa" + (" (%s)" % self.motivo if self.motivo else ""))
        r = self.p.guardar_version(self.cfg.etiqueta + ("-parcial" if parcial else ""), nota) or {}
        if not r.get("ok"):
            return self._fallar("no se pudo guardar la version: %s" % (r.get("error") or "?"))
        self.version = {"ident": r.get("ident"), "yaml": r.get("yaml"),
                        "grafo_ok": bool(r.get("grafo_ok")), "parcial": parcial}
        self._evento("version", ident=r.get("ident"), yaml=r.get("yaml"), parcial=parcial)
        if parcial:
            self.pendiente_revision = False
            estado, motivo = self._causa_parcial
            return self._terminar(estado, motivo)
        self._ir(COMPARANDO, self.motivo)

    def _comparar(self):
        ref = self.cfg.ref_yaml
        if not ref:
            self.veredicto = "NO_COMPARABLE"
            self.motivos_comparacion = ["sin mapa de referencia"]
        else:
            c = self.p.comparar(ref, self.version["yaml"]) or {}
            self.veredicto = c.get("veredicto") or "NO_COMPARABLE"
            self.motivos_comparacion = [str(m) for m in (c.get("motivos") or [])]
        self._evento("comparacion", veredicto=self.veredicto)
        # Sin grafo no se activa: la siguiente exploración retomaría un grafo
        # que ya no corresponde al mapa activo.
        if not self.version.get("grafo_ok"):
            self.motivos_comparacion.append("version sin grafo de SLAM: no se activa")
        if self.veredicto == "PASA" and self.cfg.auto_activar and self.version.get("grafo_ok"):
            self.p.activar(self.version["ident"])
            self.activada = True
            self._evento("activada", ident=self.version["ident"], activada=True)
        else:
            self.pendiente_revision = True
        self._terminar(TERMINADA, self.motivo)


def _txt(e):
    return ("%s: %s" % (type(e).__name__, e))[:300]


def ejecutar(mision, intervalo_s=1.0, dormir=time.sleep):
    """Bucle bloqueante simple para la CLI. -> estado final."""
    while not mision.final:
        mision.paso()
        if not mision.final:
            dormir(intervalo_s)
    return mision.estado


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--sim", action="store_true", help="simulacion en el dominio 77")
    ap.add_argument("--mundo", help="mundo del simulador (YAML)")
    ap.add_argument("--ref", help="YAML del mapa activo con el que comparar")
    ap.add_argument("--dir-versiones", help="directorio de versiones (NUNCA ~/maps en simulacion)")
    ap.add_argument("--grafo", default="", help="prefijo del grafo de slam_toolbox a retomar")
    ap.add_argument("--tiempo-max", type=float, default=1800.0)
    ap.add_argument("--margen-regreso", type=float, default=300.0)
    ap.add_argument("--auto-activar", action="store_true")
    ap.add_argument("--etiqueta", default="exploracion")
    ap.add_argument("--estado", default=RUTA_ESTADO_DEFECTO, help="ruta del JSON de estado")
    ap.add_argument("--salida-launch", default=None, help="fichero de registro del launch")
    ap.add_argument("--vista", default=None,
                    help="JSON de la vista en vivo para el panel (solo con --sim)")
    a = ap.parse_args(argv)

    cfg = ConfigMision(tiempo_max_s=a.tiempo_max, margen_regreso_s=a.margen_regreso,
                       ref_yaml=a.ref, auto_activar=a.auto_activar, etiqueta=a.etiqueta,
                       ruta_estado=a.estado)
    if a.sim:
        if not (a.mundo and a.dir_versiones):
            ap.error("--sim requiere --mundo y --dir-versiones")
        from mision_sim import AdaptadorSim      # solo aqui: necesita rclpy
        plat = AdaptadorSim(a.mundo, a.dir_versiones, tiempo_max_s=a.tiempo_max,
                            log_launch=a.salida_launch, vista=a.vista)
    else:
        plat = AdaptadorReal()
    m = Mision(plat, cfg, grafo_ref=a.grafo or None)

    def _senal(_s, _f):
        m.cancelar()
    signal.signal(signal.SIGINT, _senal)
    signal.signal(signal.SIGTERM, _senal)
    final = ejecutar(m)
    print(json.dumps(m._dict_estado(), ensure_ascii=False, indent=1))
    return 0 if final == TERMINADA else 1


if __name__ == "__main__":
    sys.exit(main())
