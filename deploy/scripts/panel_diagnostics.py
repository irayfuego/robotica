"""Muestras de diagnóstico de solo lectura, compartidas entre clientes del panel."""

from pathlib import Path
import re
import subprocess
import threading
import time


PERIOD = 5.0
IDLE = 30.0
SERVICES = ('robot-bringup.service', 'robot_eyes.service')
LIDAR_REPOSO_ESTADOS = ('girando', 'parando', 'en_reposo', 'arrancando')
ROS_NODES = {'voice': 'voice_command_node', 'eyes': 'robot_eyes_node', 'nav': 'bt_navigator'}


def read(path):
    try:
        return path.read_text(encoding='ascii', errors='replace')
    except OSError:
        return ''


def cpu_sample(text):
    try:
        tag, *values = text.splitlines()[0].split()
        if tag != 'cpu' or len(values) < 8:
            return None
        ticks = list(map(int, values[:8]))  # guest y guest_nice ya están incluidos
        if min(ticks) < 0:
            return None
        return sum(ticks), ticks[3] + ticks[4]
    except (IndexError, ValueError):
        return None


def cpu_percent(previous, current):
    if previous is None or current is None:
        return None
    total, idle = (after - before for before, after in zip(previous, current))
    return round(100 * (total - idle) / total, 1) if total > 0 and 0 <= idle <= total else None


def memory(text):
    values = dict(re.findall(r'(?m)^(MemTotal|MemAvailable):\s+(\d+) kB$', text))
    if len(values) != 2 or not 0 <= int(values['MemAvailable']) <= int(values['MemTotal']):
        return None
    return {'available_mib': int(values['MemAvailable']) // 1024,
            'total_mib': int(values['MemTotal']) // 1024}


def microphone(alsa):
    cards = read(alsa / 'pcm')
    if not cards:
        return None
    count = sum(int(value) for value in re.findall(r'\bcapture\s+(\d+)\b', cards))
    states = [read(path) for path in alsa.glob('card*/pcm*c/sub*/status')]
    running = any(re.search(r'(?mi)^state:\s+RUNNING\b', state) for state in states)
    observed = True if running else (False if count and len(states) >= count and all(states) else None)
    return {'streams': count, 'running': observed}


def services(run=subprocess.run):
    states = dict.fromkeys(SERVICES)
    try:
        result = run(['systemctl', 'show', '--no-pager', '--property=Id,ActiveState', *SERVICES],
                     capture_output=True, text=True, timeout=2, check=False)
    except (OSError, subprocess.TimeoutExpired):
        return states
    for group in result.stdout.split('\n\n'):
        properties = dict(line.split('=', 1) for line in group.splitlines() if '=' in line)
        name, state = properties.get('Id'), properties.get('ActiveState')
        if name in states and state in ('active', 'inactive', 'activating', 'deactivating', 'failed', 'reloading'):
            states[name] = state
    return states


class RosObserver:
    lidar_reposo = None   # último estado publicado por el nodo lidar_reposo (None = desconocido)

    def __init__(self):
        import rclpy
        from nav_msgs.msg import Odometry, Path as Plan
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy,
                               qos_profile_sensor_data)
        from rclpy.signals import SignalHandlerOptions
        from sensor_msgs.msg import LaserScan
        from std_msgs.msg import String

        self.context = Context()
        self.node = self.executor = None
        self.last = {}
        self.topics = {
            'scan': (LaserScan, '/scan', 2), 'odom': (Odometry, '/odom', 2),
            'plan': (Plan, '/plan', 30), 'eyes': (String, '/robot_eyes/state', 30),
            'voice': (String, '/robot/voice_mode', 30),
        }
        try:
            rclpy.init(args=[], context=self.context, signal_handler_options=SignalHandlerOptions.NO)
            self.node = rclpy.create_node('panel_diagnostico', context=self.context,
                                          enable_rosout=False, start_parameter_services=False)
            self.executor = SingleThreadedExecutor(context=self.context)
            self.executor.add_node(self.node)
            for key, (kind, topic, _) in self.topics.items():
                self.node.create_subscription(kind, topic, self._record(key),
                                              qos_profile_sensor_data, raw=True)
            # Estado del reposo del LIDAR: fiable + transient_local (el nodo lo publica así)
            # para recibir el último valor aunque se publicara antes de suscribirnos.
            estado_qos = QoSProfile(depth=1, history=HistoryPolicy.KEEP_LAST,
                                    reliability=ReliabilityPolicy.RELIABLE,
                                    durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.node.create_subscription(String, '/lidar_reposo/estado',
                                          self._record_lidar_reposo, estado_qos)
        except Exception:
            self.close()
            raise

    def _record(self, key):
        def seen(_):
            self.last[key] = time.monotonic()
        return seen

    def _record_lidar_reposo(self, msg):
        # Solo estados conocidos: cualquier otro texto se trata como desconocido
        self.lidar_reposo = msg.data if msg.data in LIDAR_REPOSO_ESTADOS else None

    def close(self):
        if self.executor is not None:
            self.executor.shutdown()
        if self.node is not None:
            self.node.destroy_node()
        self.context.try_shutdown()

    def wait(self, duration):
        self.executor.spin_once(timeout_sec=duration)

    def sample(self):
        names = set(self.node.get_node_names())
        now = time.monotonic()
        return {
            'nodes': {key: name in names for key, name in ROS_NODES.items()},
            'activity': {key: {'recent': key in self.last and now - self.last[key] <= seconds,
                               'publisher': self.node.count_publishers(topic) > 0}
                         for key, (_, topic, seconds) in self.topics.items()},
            # Sin el nodo vivo el último valor recibido ya no es fiable
            'lidar_reposo': self.lidar_reposo if 'lidar_reposo' in names else None,
        }


class Diagnostics:
    def __init__(self):
        self._lock = threading.Lock()
        self._worker = None
        self._viewed = self._sampled = 0.0
        self._data = None

    def get(self):
        now = time.monotonic()
        with self._lock:
            self._viewed = now
            if self._worker is None:
                self._worker = threading.Thread(target=self._refresh, name='panel-diagnostico', daemon=True)
                self._worker.start()
            age = max(0.0, now - self._sampled)
            return {'sample': self._data if age <= 3 * PERIOD else None,
                    'age_seconds': round(age, 1) if self._data is not None and age <= 3 * PERIOD else None}

    def _refresh(self):
        proc = Path('/proc')
        observer = previous = None
        next_sample = retry_ros = 0.0
        try:
            while time.monotonic() - self._viewed < IDLE:
                now = time.monotonic()
                if now >= next_sample:
                    current = cpu_sample(read(proc / 'stat'))
                    data = {'cpu_percent': cpu_percent(previous, current),
                            'memory': memory(read(proc / 'meminfo')), 'mic': microphone(proc / 'asound'),
                            'services': services(), 'ros': None}
                    previous = current
                    try:
                        if observer is None and now >= retry_ros:
                            observer = RosObserver()
                        if observer is not None:
                            data['ros'] = observer.sample()
                    except Exception:
                        if observer is not None:
                            observer.close()
                            observer = None
                        retry_ros = now + IDLE
                    with self._lock:
                        self._data, self._sampled = data, time.monotonic()
                    next_sample = now + PERIOD
                if observer is None:
                    time.sleep(.25)
                else:
                    try:
                        observer.wait(.25)
                    except Exception:
                        observer.close()
                        observer = None
                        retry_ros = now + IDLE
                        next_sample = 0.0
        finally:
            try:
                if observer is not None:
                    observer.close()
            finally:
                with self._lock:
                    self._worker = None
