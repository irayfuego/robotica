"""Ejercita el observador real con mensajes, reloj y Buffer TF simulados."""
from contextlib import redirect_stdout
import io
import math
from pathlib import Path
import runpy
import sys
from types import SimpleNamespace as Msg
import unittest
from unittest.mock import patch

SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
sys.path.insert(0, str(SCRIPTS))
MODULE = runpy.run_path(str(SCRIPTS / "score_localization.py"))
NS = MODULE["NS"]
GRID = MODULE["Grid"](80, 60, .1, (-4, -3, 0), tuple(
    100 if x in (0, 79) or y in (0, 59) else 0
    for y in range(60) for x in range(80)))


def header(t, frame):
    sec, ns = divmod(round(t*NS), NS)
    return Msg(stamp=Msg(sec=sec, nanosec=ns), frame_id=frame)


def point(x, y):
    return Msg(x=x, y=y, z=0.0)


def rotation(yaw=0):
    return Msg(x=0.0, y=0.0, z=math.sin(yaw/2), w=math.cos(yaw/2))


def map_msg(correct):
    return Msg(header=header(100, "map"),
               info=Msg(width=80, height=60, resolution=.1,
                        origin=Msg(position=point(-4, -3), orientation=rotation())),
               data=GRID.cells if correct else tuple(0 for _ in GRID.cells))


def pose_msg(t):
    cov = [0.0]*36
    cov[0], cov[7], cov[35] = .01, .01, .02
    return Msg(header=header(t, "map"),
               pose=Msg(pose=Msg(position=point(0, 0), orientation=rotation()), covariance=cov))


def scan_msg(t):
    step = math.tau/400
    ranges = []
    for j in range(400):
        a = j*step + math.pi/2  # el doble TF aplica este montaje real
        u, v = abs(math.cos(a)), abs(math.sin(a))
        ranges.append(min(3.9/max(u, 1e-8), 2.9/max(v, 1e-8)))
    return Msg(header=header(t, "laser_link"), ranges=ranges, angle_min=0.0,
               angle_increment=step, range_min=.1, range_max=10.0)


class FakeRos:
    def __init__(self, events):
        self.events = iter(events)
        self.now = 100.0
        self.map_publishers = 1
        self.lookups = []
        self.ready_tf = None

    def spin_once(self, node, timeout_sec):
        event = next(self.events, None)
        if event is None:
            self.now += timeout_sec
        else:
            t, topic, msg = event
            self.now = t
            if topic == "discovery":
                self.map_publishers = msg
            else:
                node.subs[topic](msg)
        node.tick()

    def modules(self):
        sim = self
        parameter_event = type("ParameterEvent", (), {})
        tf_error = type("TransformException", (Exception,), {})

        class Node:
            def __init__(self, name, **opts):
                assert name == "score_localization" and not opts["enable_rosout"]
                assert not opts["start_parameter_services"] and not opts["enable_logger_service"]
                assert dict(opts["parameter_overrides"]) == {
                    "start_type_description_service": False, "use_sim_time": False,
                }
                self.create_publisher(parameter_event, "/parameter_events").publish(object())
                self.publishers = self.services = self.clients = []
                self.subs = {}

            def create_subscription(self, _msg, topic, cb, _qos):
                self.subs[topic] = cb

            def create_timer(self, _period, cb):
                self.tick = cb

            def get_clock(self):
                return Msg(now=lambda: Msg(nanoseconds=round(sim.now*NS)))

            def count_publishers(self, topic):
                assert topic == "/map"
                return sim.map_publishers

            def destroy_node(self):
                assert set(self.subs) == {"/map", "/amcl_pose", "/scan", "/tf", "/tf_static"}

        class Buffer:
            def __init__(self, **opts):
                assert not opts

            def set_transform(self, tf, _authority):
                sim.ready_tf = tf

            def set_transform_static(self, _tf, _authority):
                pass

            def lookup_transform(self, target, source, stamp):
                sim.lookups.append((target, source, stamp))
                if sim.ready_tf is None or stamp > sim.ready_tf:
                    raise tf_error("TF ausente al sello")
                yaw = math.pi/2 if source == "laser_link" else 0
                return Msg(transform=Msg(translation=point(0, 0), rotation=rotation(yaw)))

        return {
            "rclpy": Msg(init=lambda args: None, ok=lambda: True, spin_once=self.spin_once,
                         try_shutdown=lambda: None),
            "rclpy.node": Msg(Node=Node),
            "rclpy.executors": Msg(ExternalShutdownException=type("Shutdown", (Exception,), {})),
            "rclpy.parameter": Msg(Parameter=lambda name, value: (name, value)),
            "rclpy.qos": Msg(QoSProfile=Msg, qos_profile_sensor_data=object(),
                             DurabilityPolicy=Msg(TRANSIENT_LOCAL=object()),
                             ReliabilityPolicy=Msg(RELIABLE=object())),
            "rclpy.time": Msg(Time=Msg(from_msg=lambda t: t.sec*NS + t.nanosec)),
            "geometry_msgs.msg": Msg(PoseWithCovarianceStamped=object()),
            "nav_msgs.msg": Msg(OccupancyGrid=object()),
            "rcl_interfaces.msg": Msg(ParameterEvent=parameter_event),
            "sensor_msgs.msg": Msg(LaserScan=object()),
            "tf2_msgs.msg": Msg(TFMessage=object()),
            "tf2_ros": Msg(Buffer=Buffer, TransformException=tf_error),
        }


class TestObserver(unittest.TestCase):
    def observe(self, events, duration=6):
        ros = FakeRos(events)
        out = io.StringIO()
        observe = MODULE["observe"]
        with patch.dict(sys.modules, ros.modules()), patch.dict(
                observe.__globals__, time=Msg(monotonic=lambda: ros.now)), redirect_stdout(out):
            rc = observe(GRID, duration, stride=4, settle=2)
        return rc, out.getvalue(), ros.lookups

    def good_events(self, *, tf=True):
        events = [(100.1, "/map", map_msg(True)), (100.3, "/amcl_pose", pose_msg(100.3))]
        for i in range(12):
            t = round(102.5+i*.15, 2)
            events.append((t, "/scan", scan_msg(t)))
            if tf:
                # El scan llega primero y debe esperar al TF con ese sello.
                events.append((t+.03, "/tf", Msg(transforms=[round(t*NS)])))
        return events

    def test_map_distinto_y_ausente(self):
        for events in ([(100.1, "/map", map_msg(False)), *self.good_events()[1:]],
                       self.good_events()[1:]):
            with self.subTest(events=len(events)):
                rc, out, lookups = self.observe(events)
                self.assertEqual(rc, 2, out)
                self.assertIn("/map ausente o distinto", out)
                self.assertFalse(lookups)

    def test_pose_antigua(self):
        events = self.good_events()
        events[1] = (100.3, "/amcl_pose", pose_msg(99.9))
        rc, out, lookups = self.observe(events)
        self.assertEqual(rc, 2, out)
        self.assertIn("falta una pose AMCL posterior", out)
        self.assertFalse(lookups)

    def test_tf_ausente(self):
        rc, out, lookups = self.observe(self.good_events(tf=False))
        self.assertEqual(rc, 2, out)
        self.assertIn("Scans con TF al sello: 0", out)
        self.assertTrue(lookups)

    def test_encaje_con_pose_fresca_y_tf_al_sello(self):
        rc, out, lookups = self.observe(self.good_events())
        self.assertEqual(rc, 0, out)
        self.assertIn("Scans con TF al sello: 12", out)
        self.assertIn("AMCL σx 0.100 m", out)
        self.assertIn("PASA", out)
        expected = {round(round(102.5+i*.15, 2)*NS) for i in range(12)}
        self.assertEqual({stamp for _, _, stamp in lookups}, expected)
        self.assertEqual({frame for _, frame, _ in lookups}, {"laser_link", "base_footprint"})

    def test_cambio_o_desaparicion_invalidan_toma(self):
        events = self.good_events()
        for change in ([(105.0, "/map", map_msg(False)), (105.2, "/map", map_msg(True))],
                       [(105.0, "discovery", 0)]):
            with self.subTest(change=change[0][1]):
                rc, out, _ = self.observe([*events, *change])
                self.assertEqual(rc, 2, out)
                self.assertNotIn("PASA", out)

    def test_reconexion_requiere_mapa_y_pose_nuevos(self):
        for reconnect, expected in (
                ([(104.5, "discovery", 1)], 2),
                ([(104.5, "discovery", 1), (104.6, "/map", map_msg(True)),
                  (104.7, "/amcl_pose", pose_msg(100.3))], 2),
                ([(104.5, "discovery", 1), (104.6, "/map", map_msg(True)),
                  (104.7, "/amcl_pose", pose_msg(104.7))], 0)):
            with self.subTest(expected=expected, events=len(reconnect)):
                events = [*self.good_events(), (104.4, "discovery", 0), *reconnect]
                for i in range(12):
                    t = round(107+i*.15, 2)
                    events.extend([(t, "/scan", scan_msg(t)),
                                   (t+.03, "/tf", Msg(transforms=[round(t*NS)]))])
                # Ampliar la observación simulada para capturar la nueva sesión.
                rc, out, _ = self.observe(events, duration=10)
                self.assertEqual(rc, expected, out)
                self.assertIn("perdió sus publicadores", out)
                if expected == 0:
                    self.assertIn("Scans con TF al sello: 12", out)
