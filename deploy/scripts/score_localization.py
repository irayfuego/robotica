#!/usr/bin/env python3
"""Puntúa /scan en un mapa guardado usando TF al sello y covarianza de AMCL."""
import argparse
from collections import Counter, deque
from dataclasses import dataclass
import math
from pathlib import Path
from statistics import median
import sys
import time

from map_versions import parse_map_yaml, parse_pgm_header

NS = 1_000_000_000


def wrapped(a):
    return math.atan2(math.sin(a), math.cos(a))


def pose_2d(position, rotation):
    norm = math.hypot(rotation.x, rotation.y, rotation.z, rotation.w)
    if not math.isfinite(norm) or norm < 1e-6 or not all(
            math.isfinite(v) for v in (position.x, position.y, position.z)):
        raise ValueError("pose inválida")
    x, y, z, w = (v/norm for v in (rotation.x, rotation.y, rotation.z, rotation.w))
    if 1 - 2*(x*x+y*y) < math.cos(math.radians(1)):
        raise ValueError("pose inclinada, se requiere una prueba planar")
    return position.x, position.y, math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))


def pgm(data):
    width, height, maximum, offset = parse_pgm_header(data)
    if data[offset-1:offset+1] == b"\r\n" and len(data) == offset + 1 + width*height:
        offset += 1
    pixels = data[offset:]
    if maximum != 255 or len(pixels) != width*height:
        raise ValueError("se requiere un PGM P5 completo de 8 bits con máximo 255")
    return width, height, pixels


@dataclass(frozen=True)
class Grid:
    width: int
    height: int
    resolution: float
    origin: tuple
    cells: tuple

    def trace(self, x, y, angle, max_range):
        """Primer obstáculo conocido por recorrido exacto de celdas."""
        ox, oy, yaw = self.origin
        c, s = math.cos(yaw), math.sin(yaw)
        gx = (c*(x-ox) + s*(y-oy)) / self.resolution
        gy = (-s*(x-ox) + c*(y-oy)) / self.resolution
        u, v = math.cos(angle-yaw), math.sin(angle-yaw)
        i, j = math.floor(gx), math.floor(gy)
        sx, sy = (1 if u >= 0 else -1), (1 if v >= 0 else -1)
        dx = self.resolution / abs(u) if abs(u) >= 1e-12 else math.inf
        dy = self.resolution / abs(v) if abs(v) >= 1e-12 else math.inf
        tx = ((i+1-gx) if sx > 0 else (gx-i))*dx if math.isfinite(dx) else dx
        ty = ((j+1-gy) if sy > 0 else (gy-j))*dy if math.isfinite(dy) else dy
        distance = 0.0
        while distance <= max_range:
            if not (0 <= i < self.width and 0 <= j < self.height):
                return "fuera", None
            value = self.cells[j*self.width+i]
            if value == -1:
                return "desconocido", None
            if value == 100:
                return "pared", distance
            distance = min(tx, ty)
            if tx <= distance + 1e-12:
                i += sx
                tx += dx
            if ty <= distance + 1e-12:
                j += sy
                ty += dy
        return "sin_pared", None

    def matches(self, other):
        return (self.width == other.width and self.height == other.height
                and math.isclose(self.resolution, other.resolution, rel_tol=1e-6)
                and all(abs(a-b) < 1e-6 for a, b in zip(self.origin[:2], other.origin[:2]))
                and abs(wrapped(self.origin[2]-other.origin[2])) < 1e-6
                and self.cells == other.cells)


def load_grid(path):
    meta = parse_map_yaml(path.read_text(encoding="utf-8-sig"))
    if not isinstance(meta, dict) or meta.get("mode", "trinary") != "trinary":
        raise ValueError("se requiere un mapa PGM en modo trinary")
    free, occ = float(meta["free_thresh"]), float(meta["occupied_thresh"])
    resolution, negate = float(meta["resolution"]), int(meta["negate"])
    origin = tuple(map(float, meta["origin"]))
    if (len(origin) != 3 or not all(math.isfinite(v) for v in origin)
            or not math.isfinite(resolution) or resolution <= 0
            or not 0 <= free < occ <= 1 or negate not in (0, 1)):
        raise ValueError("metadatos de mapa inválidos")
    width, height, image = pgm((path.parent / meta["image"]).read_bytes())
    # La imagen PGM empieza arriba. OccupancyGrid empieza abajo.
    cells = []
    for row in reversed(range(height)):
        for value in image[row*width:(row+1)*width]:
            p = (value if negate else 255-value)/255
            cells.append(0 if p <= free else 100 if p >= occ else -1)
    return Grid(width, height, resolution, origin, tuple(cells))


def score(grid, scan, laser_pose, stride):
    """Distancia observada frente a la primera celda ocupada en cada rayo."""
    if (not all(math.isfinite(v) for v in (scan.angle_min, scan.angle_increment,
                                          scan.range_min, scan.range_max))
            or scan.angle_increment == 0 or not 0 <= scan.range_min < scan.range_max):
        raise ValueError("metadatos del barrido inválidos")
    counts, sectors, errors = Counter(), set(), []
    x, y, yaw = laser_pose
    for j in range(0, len(scan.ranges), stride):
        counts["intentados"] += 1
        value = scan.ranges[j]
        if not math.isfinite(value) or not max(scan.range_min, 1e-9) <= value < scan.range_max:
            counts["inválidos"] += 1
            continue
        angle = scan.angle_min + j*scan.angle_increment
        kind, expected = grid.trace(x, y, angle+yaw, scan.range_max)
        counts[kind] += 1
        if expected is not None:
            errors.append(abs(value-expected))
            sectors.add(int((angle % math.tau) / (math.pi/2)) % 4)
    return counts, sectors, errors


def summarize(accepted, dropped, map_ok):
    counts, sectors, errors = Counter(), set(), []
    for _, _, c, s, e in accepted:
        counts.update(c)
        sectors.update(s)
        errors.extend(e)
    total = counts["intentados"]
    valid = total - counts["inválidos"]
    coverage = len(errors)/valid if valid else 0
    print(f"Scans con TF al sello: {len(accepted)}. Scans sin TF o contexto válido: {dropped}.")
    print(f"Rayos válidos: {valid}/{total}. Pared cartografiada: {len(errors)}/{valid} "
          f"({coverage:.0%}) en {len(sectors)}/4 sectores.")
    print("Excluidos del error por mapa: "
          f"desconocido {counts['desconocido']}, fuera {counts['fuera']}, sin pared {counts['sin_pared']}.")
    span = (accepted[-1][0] - accepted[0][0])/NS if accepted else 0
    if (not map_ok or len(accepted) < 10 or span < 1 or dropped > len(accepted)/2
            or valid < 0.4*total or coverage < .60 or len(sectors) < 3):
        print("INCONCLUSO: mapa, sincronización o cobertura insuficientes.")
        return 2
    _, anchor, *_ = accepted[0]
    if any(math.hypot(p[0]-anchor[0], p[1]-anchor[1]) > .05
           or abs(wrapped(p[2]-anchor[2])) > math.radians(3) for _, p, *_ in accepted):
        print("INCONCLUSO: la pose TF se movió durante la toma en parado.")
        return 2
    p50 = median(errors)
    p95 = sorted(errors)[math.ceil(len(errors)*.95)-1]
    passed = p50 <= .10 and p95 <= .30
    print(f"Residuo de rango P50 {p50:.3f} m, P95 {p95:.3f} m. "
          f"{'PASA' if passed else 'FALLA'} los umbrales de encaje.")
    return 0 if passed else 1


def covariance_report(msg):
    p, cov = msg.pose.pose, msg.pose.covariance
    x, y, yaw = pose_2d(p.position, p.orientation)
    variances = [cov[i] for i in (0, 7, 35)]
    cross = [cov[i] for i in (1, 5, 11)]
    if not all(math.isfinite(v) and v >= 0 for v in variances) or not all(
            math.isfinite(v) for v in cross):
        raise ValueError("covarianza AMCL inválida")
    sx, sy, sa = map(math.sqrt, variances)
    print(f"AMCL en map: x {x:.3f} m, y {y:.3f} m, yaw {math.degrees(yaw):+.2f}°.")
    print(f"AMCL σx {sx:.3f} m, σy {sy:.3f} m, σyaw {math.degrees(sa):.2f}°. "
          f"Covarianzas xy, x-yaw, y-yaw: {cross}.")


def observe(grid, duration, stride, settle):
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav_msgs.msg import OccupancyGrid
    from rcl_interfaces.msg import ParameterEvent
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan
    from tf2_msgs.msg import TFMessage
    from tf2_ros import Buffer, TransformException

    def ns(header):
        return header.stamp.sec*NS + header.stamp.nanosec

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
                "score_localization", use_global_arguments=False, enable_rosout=False,
                start_parameter_services=False, enable_logger_service=False,
                parameter_overrides=[Parameter("start_type_description_service", value=False),
                                     Parameter("use_sim_time", value=False)])
            if list(self.publishers) or list(self.services) or list(self.clients):
                raise RuntimeError("se detectó una entidad ROS de escritura o servicio")
            self.buffer = Buffer()
            self.map_verified_at = self.get_clock().now().nanoseconds
            self.map_ok = False
            self.pose = None
            self.last_scan = 0
            self.pending = deque()
            self.accepted = []
            self.dropped = 0
            latched = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(OccupancyGrid, "/map", self.on_map, latched)
            self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self.on_pose, latched)
            self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
            self.create_subscription(TFMessage, "/tf", self.on_tf, qos_profile_sensor_data)
            self.create_subscription(TFMessage, "/tf_static", self.on_static, latched)
            self.create_timer(.05, self.flush)

        def clear(self):
            self.pending.clear()
            self.accepted.clear()
            self.dropped = 0

        def on_map(self, msg):
            try:
                meta = msg.info
                rx = Grid(meta.width, meta.height, meta.resolution,
                          pose_2d(meta.origin.position, meta.origin.orientation), tuple(msg.data))
                matches = msg.header.frame_id == "map" and grid.matches(rx)
            except ValueError:
                matches = False
            if matches != self.map_ok:
                self.clear()
                self.pose = None
                if matches:
                    self.map_verified_at = self.get_clock().now().nanoseconds
                    print("/map verificado. Ya puede enviar 2D Pose Estimate.", flush=True)
            self.map_ok = matches

        def check_map_presence(self):
            # /map es estático y puede permanecer en silencio. Solo invalidar
            # cuando el grafo ya no anuncia ningún publicador de ese tópico.
            if self.map_ok and self.count_publishers("/map") == 0:
                self.map_ok = False
                self.pose = None
                self.clear()
                print("/map perdió sus publicadores. Espere al mapa y envíe otra pose.",
                      flush=True)

        def on_pose(self, msg):
            stamp = ns(msg.header)
            if (self.map_ok and msg.header.frame_id == "map"
                    and self.map_verified_at <= stamp <= self.get_clock().now().nanoseconds + NS//10
                    and (self.pose is None or stamp > ns(self.pose.header))):
                self.pose = msg
                self.clear()

        def on_tf(self, msg):
            for tf in msg.transforms:
                self.buffer.set_transform(tf, "observado")

        def on_static(self, msg):
            for tf in msg.transforms:
                self.buffer.set_transform_static(tf, "observado")

        def on_scan(self, msg):
            stamp = ns(msg.header)
            if not self.map_ok or self.pose is None or stamp < ns(self.pose.header) + settle*NS:
                return
            age = self.get_clock().now().nanoseconds - stamp
            if stamp <= self.last_scan or not -NS//10 <= age <= NS//2:
                self.dropped += 1
                return
            self.last_scan = stamp
            if len(self.pending) == 40:
                self.pending.popleft()
                self.dropped += 1
            self.pending.append((time.monotonic(), msg))

        def flush(self):
            self.check_map_presence()
            while self.pending:
                queued, msg = self.pending[0]
                try:
                    stamp = Time.from_msg(msg.header.stamp)
                    laser = self.buffer.lookup_transform("map", msg.header.frame_id, stamp).transform
                    base = self.buffer.lookup_transform("map", "base_footprint", stamp).transform
                except TransformException:
                    if time.monotonic() - queued < .5:
                        return
                    self.pending.popleft()
                    self.dropped += 1
                    continue
                self.pending.popleft()
                try:
                    quality = score(grid, msg, pose_2d(laser.translation, laser.rotation), stride)
                    base_pose = pose_2d(base.translation, base.rotation)
                except ValueError:
                    self.dropped += 1
                    continue
                self.accepted.append((ns(msg.header), base_pose, *quality))

    rclpy.init(args=[])
    try:
        node = Observer()
        try:
            print("Escuchando. Espere la confirmación de /map antes de enviar la pose.",
                  flush=True)
            until = time.monotonic() + duration
            while rclpy.ok() and time.monotonic() < until:
                rclpy.spin_once(node, timeout_sec=.05)
            node.check_map_presence()
            print("/map coincide con el YAML y los píxeles" if node.map_ok
                  else "INCONCLUSO: /map ausente o distinto del fichero local.")
            if node.pose is None:
                print("INCONCLUSO: falta una pose AMCL posterior al inicio con el mapa confirmado.")
                return 2
            try:
                covariance_report(node.pose)
            except ValueError as exc:
                print(f"INCONCLUSO: {exc}.")
                return 2
            return summarize(node.accepted, node.dropped+len(node.pending), node.map_ok)
        finally:
            node.destroy_node()
    except ExternalShutdownException:
        return 2
    finally:
        rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mapa", type=Path, required=True, help="YAML local del mapa activo")
    parser.add_argument("--segundos", type=float, default=30)
    parser.add_argument("--paso", type=int, default=4, help="usar uno de cada N rayos")
    parser.add_argument("--asentamiento", type=float, default=2,
                        help="espera tras el sello AMCL (mayor que su transform_tolerance)")
    a = parser.parse_args()
    if not (5 <= a.segundos <= 120 and 1 <= a.paso <= 12 and 1 < a.asentamiento < a.segundos-2):
        parser.error("tiempo, paso o asentamiento fuera de rango")
    try:
        return observe(load_grid(a.mapa), a.segundos, a.paso, a.asentamiento)
    except (ImportError, OSError, ValueError, RuntimeError, TypeError, KeyError) as exc:
        print(f"INCONCLUSO: {exc}", file=sys.stderr)
        return 2
    except KeyboardInterrupt:
        return 2


if __name__ == "__main__":
    sys.exit(main())
