"""Diagnóstico offline: no systemd, audio, conexiones ROS ni Pi reales."""

import json
from pathlib import Path
import subprocess
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from test_map_versions import mv  # añade deploy/scripts a sys.path
import panel_diagnostics as diag
import robot_panel


class DiagnosticTests(unittest.TestCase):
    def test_cpu_and_memory(self):
        first = diag.cpu_sample('cpu 10 2 3 100 2 3 4 5 99 99\n')
        second = diag.cpu_sample('cpu 20 2 3 110 2 3 4 5 99 99\n')
        self.assertEqual(diag.cpu_percent(first, second), 50.0)
        self.assertIsNone(diag.cpu_percent(second, first))
        self.assertIsNone(diag.cpu_sample('cpu mal'))
        self.assertIsNone(diag.memory('MemAvailable: 9999 kB'))
        self.assertEqual(diag.memory('MemTotal: 2048 kB\nMemAvailable: 1024 kB\n'),
                         {'available_mib': 1, 'total_mib': 2})

    def test_microphone_uses_state_only(self):
        with tempfile.TemporaryDirectory() as tmp:
            alsa = Path(tmp)
            self.assertIsNone(diag.microphone(alsa))
            (alsa / 'pcm').write_text('00-00: named microphone : capture 1\n', encoding='ascii')
            self.assertEqual(diag.microphone(alsa), {'streams': 1, 'running': None})
            status = alsa / 'card0/pcm0c/sub0/status'
            status.parent.mkdir(parents=True)
            status.write_text('closed\n', encoding='ascii')
            self.assertFalse(diag.microphone(alsa)['running'])
            status.write_text('state: RUNNING\nowner_pid: 1234\n', encoding='ascii')
            self.assertEqual(diag.microphone(alsa), {'streams': 1, 'running': True})

    def test_systemd_timeout_and_results(self):
        def timeout(argv, **kwargs):
            self.assertEqual(argv[:2], ['systemctl', 'show'])
            raise subprocess.TimeoutExpired(argv, 2)
        self.assertEqual(diag.services(timeout), dict.fromkeys(diag.SERVICES))
        output = 'Id=robot_eyes.service\nActiveState=active\n\nId=robot-bringup.service\nActiveState=failed\n'
        self.assertEqual(diag.services(lambda *a, **k: SimpleNamespace(stdout=output)),
                         {'robot-bringup.service': 'failed', 'robot_eyes.service': 'active'})

    def test_raw_activity_tracks_time_without_keeping_payload(self):
        observer = diag.RosObserver.__new__(diag.RosObserver)
        observer.last = {}
        observer.topics = {'scan': (None, '/scan', 2)}
        observer.node = SimpleNamespace(get_node_names=lambda: ['bt_navigator', 'secret'],
                                        count_publishers=lambda topic: 1)
        with patch.object(diag.time, 'monotonic', return_value=10):
            observer._record('scan')(b'contenido privado ficticio')
            self.assertEqual(observer.sample()['activity']['scan'], {'recent': True, 'publisher': True})
            self.assertEqual(observer.sample()['nodes'], {'nav': True, 'voice': False, 'eyes': False})
        with patch.object(diag.time, 'monotonic', return_value=13):
            self.assertFalse(observer.sample()['activity']['scan']['recent'])
        self.assertEqual(observer.last, {'scan': 10})

    def test_no_ros_keeps_system_data_and_worker_idles(self):
        worker = diag.Diagnostics()
        worker._viewed = 100.0
        clock = [100.0]

        def advance(duration):
            clock[0] += duration
        with patch.object(diag.time, 'monotonic', side_effect=lambda: clock[0]), \
             patch.object(diag.time, 'sleep', side_effect=advance), \
             patch.object(diag, 'read', side_effect=lambda p: 'MemTotal: 2048 kB\nMemAvailable: 1024 kB\n'), \
             patch.object(diag, 'microphone', return_value=None), \
             patch.object(diag, 'services', return_value=dict.fromkeys(diag.SERVICES)) as units, \
             patch.object(diag, 'RosObserver', side_effect=ImportError) as ros:
            worker._refresh()
        self.assertIsNone(worker._worker)
        self.assertIsNone(worker._data['ros'])
        self.assertEqual(worker._data['memory']['available_mib'], 1)
        self.assertEqual(units.call_count, 6)
        ros.assert_called_once()

    def test_cache_shared_and_get_only_route(self):
        worker = diag.Diagnostics()
        worker._data = {'memory': None}
        worker._sampled = 100
        with patch.object(diag.time, 'monotonic', return_value=105), \
             patch.object(diag.threading, 'Thread') as launch, \
             patch.object(robot_panel, '_diagnostics', worker):
            handler = SimpleNamespace(path='/diagnostico', _send=lambda *a: replies.append(a))
            replies = []
            robot_panel.Handler.do_GET(handler)
            robot_panel.Handler.do_GET(handler)
            launch.assert_called_once()
            self.assertEqual(replies[0], replies[1])
            self.assertEqual(replies[0][0], 200)
            self.assertEqual(json.loads(replies[0][1]), {'sample': {'memory': None}, 'age_seconds': 5})
        with patch.object(diag.time, 'monotonic', return_value=120):
            self.assertIsNone(worker.get()['sample'])
        self.assertIn('Retomar desde el primer nodo', robot_panel.PAGE)
        self.assertIn("fetch('/diagnostico',{cache:'no-store'})", robot_panel.PAGE)
