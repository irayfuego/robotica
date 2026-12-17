#!/usr/bin/env python3
"""Agrega eventos de voz y ojos sin escuchar audio ni recibir transcripciones."""
import argparse
from collections import Counter, defaultdict
from dataclasses import dataclass
import math
from statistics import median
import sys
import time

ACKABLE = ("listening", "thinking_loop", "speaking")
START = {"thinking_loop": "pensamiento", "speaking": "locución",
         "conversation_start": "conversación"}
STOP = {"thinking_loop_stop": "pensamiento", "speaking_stop": "locución",
        "conversation_stop": "conversación"}


@dataclass
class Edge:
    since: float
    latest: float
    ambiguous: bool = False
    overlap: bool = False


class Measurements:
    def __init__(self, ack_window=1.0, link_window=8.0, conversation_window=45.0):
        self.ack_window = ack_window
        self.link_window = link_window
        self.conversation_window = conversation_window
        self.events = Counter()
        self.issues = Counter()
        self.values = defaultdict(list)
        self.active = {}
        self.acks = {}
        self.links = {}

    def add(self, name, elapsed):
        self.values[name].append(elapsed*1000)

    def offer(self, registry, key, now, limit):
        previous = registry.get(key)
        ambiguous = previous is not None and now - previous.since <= limit
        if key in registry:
            self.issues["inicio solapado, duplicado o sin par: " + key] += 1
        registry[key] = Edge(now, now, ambiguous)

    def take(self, registry, key, now, limit, metric):
        edge = registry.pop(key, None)
        if edge is None or edge.ambiguous or now - edge.since > limit:
            self.issues["sin par inequívoco: " + key] += 1
        else:
            self.add(metric, now - edge.since)

    def on_state(self, label, now):
        if label in ACKABLE:
            self.events["estado " + label] += 1
            self.take(self.acks, label, now, self.ack_window, "orden → estado " + label)

    def on_behavior(self, label, now):
        if label not in ACKABLE and label not in START and label not in STOP:
            return
        self.events["señal " + label] += 1
        if label in ACKABLE:
            self.offer(self.acks, label, now, self.ack_window)
        if label == "listening":
            if "pensamiento" in self.active or "locución" in self.active:
                self.issues["listening durante pensamiento o locución"] += 1
                self.links.pop("escucha", None)
                self.links.pop("fin de locución", None)
                return
            self.links.pop("fin de pensamiento", None)
            self.offer(self.links, "escucha", now, self.link_window)
            if "fin de locución" in self.links:
                self.take(self.links, "fin de locución", now, self.link_window,
                          "fin de locución → siguiente escucha")
        elif label in START:
            self.start(START[label], now)
        else:
            self.stop(STOP[label], now)

    def start(self, stage, now):
        edge = self.active.get(stage)
        if edge is not None:
            if stage == "conversación":
                if now - edge.latest <= self.conversation_window + 2.0:
                    edge.latest = now
                    self.events["renovaciones de conversación"] += 1
                else:
                    self.issues["conversación anterior sin cierre"] += 1
                    self.active[stage] = Edge(now, now)
                    self.events["aperturas de conversación observadas"] += 1
            else:
                edge.ambiguous = True
                self.issues["inicio solapado o duplicado: " + stage] += 1
            return
        self.active[stage] = edge = Edge(now, now)
        if stage == "pensamiento":
            self.links.pop("fin de pensamiento", None)
            self.take(self.links, "escucha", now, self.link_window, "escucha → pensamiento")
            other = "locución"
        elif stage == "locución":
            self.links.pop("escucha", None)
            self.links.pop("fin de locución", None)
            if "fin de pensamiento" in self.links:
                self.take(self.links, "fin de pensamiento", now, self.link_window,
                          "fin de pensamiento → locución")
            other = "pensamiento"
        else:
            self.events["aperturas de conversación observadas"] += 1
            return
        if other in self.active:
            edge.overlap = self.active[other].overlap = True
            self.issues["pensamiento y locución solapados"] += 1

    def stop(self, stage, now):
        edge = self.active.pop(stage, None)
        if edge is None or edge.ambiguous:
            self.issues["cierre sin inicio inequívoco: " + stage] += 1
            return
        if stage == "conversación":
            if now - edge.latest > self.conversation_window + 2.0:
                self.issues["cierre de conversación fuera de ventana"] += 1
                return
            self.add("última apertura/renovación → cierre", now - edge.latest)
            self.events["cierres de conversación emparejados"] += 1
        elif not edge.overlap:
            self.links["fin de " + stage] = Edge(now, now)
        self.add("duración " + stage, now - edge.since)

    def report(self):
        if not self.events:
            print("SIN DATOS: no llegaron señales o estados de la lista observada.")
            return 2
        for label, amount in sorted(self.events.items()):
            print(f"{label}: {amount}")
        for label, samples in sorted(self.values.items()):
            p95 = sorted(samples)[math.ceil(.95*len(samples))-1]
            print(f"{label}: n={len(samples)}, mediana={median(samples):.1f} ms, P95={p95:.1f} ms")
        for stage in sorted(self.active):
            print(f"intervalo censurado al acabar: {stage}")
        for label in sorted(self.acks):
            print(f"orden final pendiente de estado: {label}")
        for label, amount in sorted(self.issues.items()):
            print(f"{label}: {amount}")
        if not self.values:
            print("DATOS PARCIALES: sin intervalos emparejados.")
            return 2
        return 0


def observe(measurements, seconds, warmup):
    import rclpy
    from rcl_interfaces.msg import ParameterEvent
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from std_msgs.msg import String

    class NoParameterOutput:
        def publish(self, _event):
            pass

    class Observer(Node):
        def create_publisher(self, msg_type, topic, *args, **kwargs):
            if msg_type is ParameterEvent and topic == "/parameter_events":
                return NoParameterOutput()
            raise RuntimeError("el observador solo permite suscripciones")

        def __init__(self):
            super().__init__(
                "observe_voice_eyes", use_global_arguments=False, enable_rosout=False,
                start_parameter_services=False, enable_logger_service=False,
                parameter_overrides=[Parameter("start_type_description_service", value=False),
                                     Parameter("use_sim_time", value=False)])
            if list(self.publishers) or list(self.services) or list(self.clients):
                raise RuntimeError("se detectó una entidad de escritura o servicio")
            self.recording = False
            self.create_subscription(String, "/robot_eyes/behavior", self.on_behavior, 10)
            self.create_subscription(String, "/robot_eyes/state", self.on_state, 10)

        def on_behavior(self, msg):
            if self.recording:
                measurements.on_behavior(msg.data, time.monotonic())

        def on_state(self, msg):
            if self.recording:
                measurements.on_state(msg.data, time.monotonic())

    rclpy.init(args=[])
    try:
        node = Observer()
        try:
            def spin(duration):
                end = time.monotonic() + duration
                while rclpy.ok() and time.monotonic() < end:
                    rclpy.spin_once(node, timeout_sec=.05)

            print(f"Descubrimiento {warmup:g} s. Espera la señal de inicio.", flush=True)
            spin(warmup)
            node.recording = True
            print(f"INICIO: observación de {seconds:g} s, solo estados.", flush=True)
            spin(seconds)
        finally:
            node.destroy_node()
    except (ExternalShutdownException, KeyboardInterrupt):
        print("Sesión interrumpida. Resumen parcial.")
        measurements.report()
        return 130
    finally:
        rclpy.try_shutdown()
    return measurements.report()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--segundos", type=float, default=120.0)
    parser.add_argument("--espera", type=float, default=5.0)
    parser.add_argument("--ventana-conversacion", type=float, default=45.0)
    a = parser.parse_args()
    if not (10 <= a.segundos <= 600 and 0 <= a.espera <= 30
            and 0 < a.ventana_conversacion <= 300):
        parser.error("duración, espera o ventana fuera de rango")
    try:
        return observe(Measurements(conversation_window=a.ventana_conversacion), a.segundos, a.espera)
    except (ImportError, RuntimeError) as exc:
        print(f"Observación inconclusa: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
