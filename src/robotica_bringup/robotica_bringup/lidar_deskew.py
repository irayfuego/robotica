"""Compensa la rotación de un barrido D2 con velocidad angular de la IMU."""
from bisect import bisect_right
from collections import deque
from dataclasses import dataclass
import math
import time


@dataclass(frozen=True)
class Mount:
    """Pose horizontal del láser respecto a base_link."""
    x: float
    y: float
    yaw: float


def planar_mount(transform):
    p, q = transform.translation, transform.rotation
    norm = math.hypot(q.x, q.y, q.z, q.w)
    if not math.isfinite(norm) or norm < 1e-6 or not all(
            math.isfinite(v) for v in (p.x, p.y, p.z)):
        raise ValueError("transformación estática inválida")
    x, y, z, w = (v / norm for v in (q.x, q.y, q.z, q.w))
    if 1 - 2 * (x*x + y*y) < math.cos(math.radians(1)):
        raise ValueError("la prueba requiere ejes Z verticales y del mismo signo")
    return Mount(p.x, p.y, math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z)))


class NeedImu(ValueError):
    """Faltan muestras futuras para cerrar el intervalo."""


def yaw_deltas(samples, times, reference, max_gap=0.080):
    """Integra tasas linealmente interpoladas y devuelve yaw(t) - yaw(ref)."""
    knots = [t for t, _ in samples]
    if len(knots) < 2:
        raise NeedImu("todavía faltan muestras IMU")
    first = min(reference, min(times))
    last = max(reference, max(times))
    if first < knots[0]:
        raise ValueError("la IMU no cubre el principio del barrido")
    if last > knots[-1]:
        raise NeedImu("la IMU aún no cubre el final del barrido")
    start = min(bisect_right(knots, first) - 1, len(knots) - 2)
    end = bisect_right(knots, last)
    if end == len(knots) or knots[end - 1] < last:
        end = min(end + 1, len(knots))
    local = samples[start:end]
    integral = [0.0]
    for (a, wa), (b, wb) in zip(local, local[1:]):
        if not 0 < b-a <= max_gap:
            raise ValueError("hueco o salto de sello IMU dentro del barrido")
        integral.append(integral[-1] + (wa+wb)*(b-a)*0.5)

    def evaluate(t):
        i = bisect_right(knots, t) - 1 - start
        dt = t - local[i][0]
        if dt == 0:
            return integral[i]
        a, wa = local[i]
        b, wb = local[i+1]
        return integral[i] + wa*dt + (wb-wa)*dt*dt/(2*(b-a))

    offset = evaluate(reference)
    return [evaluate(t) - offset for t in times]


def timing(stamp, scan_time, time_increment, angle_min, increment, count, mode, delay, phase):
    bin_angle = math.tau / max(1, count)
    if not all(math.isfinite(x) for x in (stamp, scan_time, time_increment, angle_min, increment)):
        raise ValueError("metadatos de barrido no finitos")
    if (count != 400 or not 0.05 <= scan_time <= 0.30 or time_increment <= 0
            or abs(abs(increment) - bin_angle) > 1e-5):
        raise ValueError("se requieren 400 bins D2, una vuelta válida y tiempo por rayo no nulo")
    if mode == "legacy":
        if increment <= 0 or abs(angle_min) > 1e-5:
            raise ValueError("legacy requiere la malla original antihoraria desde cero")
        reference = stamp - delay
        fractions = [(-(angle_min + j*increment) - phase) % math.tau / math.tau
                     for j in range(count)]
        # El redondeo del driver y la corrección por distancia mezclan ambas
        # orillas de la frontera. No atribuir un tiempo a sus bins contiguos.
        keep = [min(f, 1-f)*count > 1.5 for f in fractions]
        times = [reference + scan_time*(f-0.5) for f in fractions]
    else:
        if increment >= 0 or abs(time_increment - scan_time/count) > 1e-6:
            raise ValueError("first_ray requiere lidar-tiempo con bins horarios en orden temporal")
        reference = stamp + scan_time/2
        times = [stamp + j*time_increment for j in range(count)]
        keep = [True] * count
    if reference <= 0 or min(times) <= 0:
        raise ValueError("el intervalo estimado cae fuera del reloj ROS")
    return reference, times, keep


def reproject(ranges, intensities, angle_min, angle_increment,
              range_min, range_max, delta, keep, mount):
    count = len(ranges)
    step = math.tau / count
    corrected = [math.inf] * count
    intensity = [0.0] * count if len(intensities) == count else []
    cm, sm = math.cos(mount.yaw), math.sin(mount.yaw)
    for i, distance in enumerate(ranges):
        if not keep[i] or not math.isfinite(distance) or not range_min <= distance <= range_max:
            continue
        angle = angle_min + i*angle_increment + mount.yaw
        x = mount.x + distance*math.cos(angle)
        y = mount.y + distance*math.sin(angle)
        c, s = math.cos(delta[i]), math.sin(delta[i])
        x, y = c*x - s*y - mount.x, s*x + c*y - mount.y
        new_distance = math.hypot(x, y)
        if not range_min <= new_distance <= range_max:
            continue
        new_angle = math.atan2(-sm*x + cm*y, cm*x + sm*y)
        j = math.floor(new_angle/step + 0.5) % count
        if new_distance < corrected[j]:
            corrected[j] = new_distance
            if intensity:
                intensity[j] = intensities[i]
    return corrected, intensity


def main(args=None):
    """Nodo opcional de entrada /scan y salida /scan_deskew."""
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import (
        DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data,
    )
    from sensor_msgs.msg import Imu, LaserScan
    from tf2_msgs.msg import TFMessage

    def stamp_s(stamp):
        return stamp.sec + stamp.nanosec * 1e-9

    class DeskewNode(Node):
        def __init__(self):
            super().__init__("lidar_deskew")
            self.enabled = self.declare_parameter("enabled", False).value
            self.mode = self.declare_parameter("input_timing", "legacy").value
            self.delay = self.declare_parameter("stamp_delay_sec", -1.0).value
            phase_deg = self.declare_parameter("legacy_phase_cw_deg", -1.0).value
            self.phase = math.radians(phase_deg)
            if not self.enabled:
                self.get_logger().info("Deskew desactivado; /scan sigue siendo la entrada de SLAM.")
                return
            valid = (
                self.mode == "legacy" and 0 <= self.delay <= 0.5 and 0 <= phase_deg < 360
                or self.mode == "first_ray" and self.delay == -1.0 and phase_deg == -1.0
            )
            if not valid:
                self.get_logger().error("Parámetros de fase/retardo incompatibles con input_timing.")
                self.enabled = False
                return
            self.mounts = {}
            self.bad_mounts = set()
            self.imu = deque()
            self.imu_rx = -math.inf  # reloj monótono de la última muestra IMU aceptada
            self.pending = deque()
            self.last_scan = 0.0
            self.last_warning = -math.inf
            self.pub = self.create_publisher(LaserScan, "/scan_deskew", qos_profile_sensor_data)
            self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
            self.create_subscription(Imu, "/imu/data_raw", self.on_imu, qos_profile_sensor_data)
            static_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                                    durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(TFMessage, "/tf_static", self.on_static, static_qos)
            self.create_timer(0.05, self.flush)

        def warn(self, message):
            now = time.monotonic()
            if now - self.last_warning >= 5:
                self.get_logger().warn(message)
                self.last_warning = now

        def on_static(self, msg):
            for tf in msg.transforms:
                frame = tf.child_frame_id
                if tf.header.frame_id != "base_link" or frame not in ("imu_link", "laser_link"):
                    continue
                try:
                    mount = planar_mount(tf.transform)
                    if frame in self.mounts and self.mounts[frame] != mount:
                        raise ValueError("TF estático contradictorio")
                    self.mounts[frame] = mount
                except ValueError:
                    self.bad_mounts.add(frame)
            self.flush()

        def on_imu(self, msg):
            t, w = stamp_s(msg.header.stamp), msg.angular_velocity.z
            if (msg.header.frame_id != "imu_link" or t <= 0
                    or msg.angular_velocity_covariance[0] < 0 or not math.isfinite(w)):
                return
            if self.imu and t <= self.imu[-1][0]:
                if t < self.imu[-1][0]:
                    self.imu.clear()
                    self.pending.clear()
                    self.last_scan = 0.0
                    self.warn("Salto hacia atrás del reloj IMU; historial descartado.")
                else:
                    return
            self.imu.append((t, w))
            self.imu_rx = time.monotonic()
            while t - self.imu[0][0] > 4:
                self.imu.popleft()
            self.flush()

        def on_scan(self, msg):
            stamp = stamp_s(msg.header.stamp)
            if stamp == self.last_scan:
                return
            if stamp < self.last_scan:
                self.pending.clear()
                self.imu.clear()
                self.warn("Salto hacia atrás del reloj LIDAR; historial descartado.")
            self.last_scan = stamp
            if (msg.header.frame_id != "laser_link"
                    or not 0 < msg.range_min < msg.range_max < math.inf):
                self.warn("Barrido sin marco laser_link o límites de rango válidos.")
                return
            try:
                scan_timing = timing(stamp, msg.scan_time, msg.time_increment, msg.angle_min,
                                     msg.angle_increment, len(msg.ranges), self.mode,
                                     self.delay, self.phase)
            except ValueError as exc:
                self.warn(str(exc))
                return
            if len(self.pending) == 6:
                self.pending.popleft()
                self.warn("Cola deskew llena; barrido descartado.")
            self.pending.append((time.monotonic(), msg, scan_timing))
            self.flush()

        def flush(self):
            while self.pending:
                queued, msg, (reference, times, keep) = self.pending[0]
                try:
                    if self.bad_mounts:
                        raise ValueError("TF estático inválido, deskew sin salida")
                    if len(self.mounts) != 2:
                        raise NeedImu("faltan TF estáticos laser_link o imu_link")
                    delta = yaw_deltas(list(self.imu), times, reference)
                except NeedImu as exc:
                    if time.monotonic() - queued < 0.35:
                        return
                    if ("laser_link" in self.mounts and not self.bad_mounts
                            and time.monotonic() - self.imu_rx > 1.0):
                        # Sin IMU (placa RRC apagada o desconectada): publicar la
                        # vuelta reordenada y sin compensar, para que /scan no
                        # desaparezca de SLAM ni de Foxglove.
                        delta = [0.0] * len(times)
                        self.warn("Sin IMU desde hace más de 1 s: /scan sale sin compensar el giro.")
                    else:
                        self.warn(str(exc))
                        self.pending.popleft()
                        continue
                except ValueError as exc:
                    self.warn(str(exc))
                    self.pending.popleft()
                    continue
                self.pending.popleft()
                ranges, intensities = reproject(
                    msg.ranges, msg.intensities, msg.angle_min, msg.angle_increment,
                    msg.range_min, msg.range_max, delta, keep, self.mounts["laser_link"])
                if not any(math.isfinite(value) for value in ranges):
                    self.warn("El barrido no contiene ecos utilizables.")
                    continue
                out = LaserScan()
                out.header.frame_id = msg.header.frame_id
                ns = round(reference * 1e9)
                out.header.stamp.sec, out.header.stamp.nanosec = divmod(ns, 1_000_000_000)
                out.angle_min = 0.0
                out.angle_increment = math.tau / len(ranges)
                out.angle_max = (len(ranges) - 1) * out.angle_increment
                out.scan_time = msg.scan_time
                out.time_increment = 0.0
                out.range_min, out.range_max = msg.range_min, msg.range_max
                out.ranges, out.intensities = ranges, intensities
                self.pub.publish(out)

    rclpy.init(args=args)
    node = DeskewNode()
    try:
        if node.enabled:
            rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
