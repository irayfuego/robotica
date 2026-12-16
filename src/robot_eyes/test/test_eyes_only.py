"""Pruebas offline del perfil de ojos con ROS, SPI y GPIO sustituidos."""
import importlib.util
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, call, patch

from PIL import Image

from robot_eyes import ros_node
from robot_eyes.display_driver import DualDisplayController, GC9A01
from robot_eyes.eye_renderer import EyeState


class EyesOnlyTests(unittest.TestCase):
    def make_node(self):
        node = object.__new__(ros_node.RobotEyesNode)
        node._eyes_only = True
        node._ready = True
        node._display_retry_at = 0.0
        node._display_retry_delay = 1.0
        node._last_frame_state = None
        node._tilt_swap = False
        node._display = Mock()
        node._engine = Mock()
        node._engine.get_states.return_value = (EyeState(), EyeState())
        node._renderer = Mock()
        return node

    def test_shutdown_blanks_screens_before_cleanup(self):
        for eyes_only in (True, False):
            with self.subTest(eyes_only=eyes_only):
                node = self.make_node()
                node._eyes_only = eyes_only
                node._display_thread = Mock()
                with patch.object(node, "_log_info"):
                    node.shutdown()
                node._display_thread.join.assert_called_once_with(timeout=2.0)
                self.assertEqual(node._display.mock_calls,
                                 [call.fill_both((0, 0, 0)), call.cleanup()])
                self.assertFalse(node._running)

    def test_shutdown_skips_blank_when_display_never_started_or_fails(self):
        node = self.make_node()
        node._ready = False
        with patch.object(node, "_log_info"):
            node.shutdown()
        self.assertEqual(node._display.mock_calls, [call.cleanup()])
        node = self.make_node()
        node._display.fill_both.side_effect = OSError("SPI")
        with patch.object(node, "_log_info"), patch.object(node, "_log_error") as log_error:
            node.shutdown()
        node._display.cleanup.assert_called_once()
        log_error.assert_called_once()

    def test_profile_caps_fps_and_disables_local_tts(self):
        with patch.object(ros_node, "HAS_ROS", False), patch.object(
            ros_node.AnimationEngine, "start"
        ), patch.object(ros_node.threading.Thread, "start"):
            self.assertEqual(ros_node.RobotEyesNode()._fps, 30)
            profile = ros_node.RobotEyesNode(eyes_only=True)
            self.assertEqual(profile._fps, 15)
            self.assertFalse(profile._tts_local)

    def test_render_omits_static_but_preserves_clock_driven_effects(self):
        node = self.make_node()
        node._draw_frame()
        node._draw_frame()
        self.assertEqual(node._renderer.render.call_count, 2)
        self.assertEqual(node._display.update.call_count, 1)
        for state in (EyeState(overlay="tear"), EyeState(pupil_style="spiral")):
            node._engine.get_states.return_value = (state, EyeState())
            node._draw_frame()
            node._draw_frame()
        self.assertEqual(node._display.update.call_count, 5)
        node._eyes_only = False
        node._engine.get_states.return_value = (EyeState(), EyeState())
        node._draw_frame()
        node._draw_frame()
        self.assertEqual(node._display.update.call_count, 7)
        self.assertFalse(node._display.update.call_args.kwargs["skip_unchanged"])

    def test_update_failure_retries_same_state(self):
        node = self.make_node()
        node._display.update.side_effect = [OSError("SPI"), None]
        with patch("builtins.print"):
            node._draw_frame()
            node._draw_frame()
            node._draw_frame()
        self.assertEqual(node._display.update.call_count, 2)

    def test_initialization_retry_waits_and_recovers(self):
        node = self.make_node()
        node._ready = False
        node._display_retry_at = 2.0
        node._display.begin.side_effect = [OSError("SPI"), None]
        with patch.object(ros_node, "HAS_ROS", False), patch.object(
            ros_node.time, "monotonic", side_effect=[1.0, 2.0, 2.0, 2.5, 3.0]
        ), patch.object(node, "_log_error"):
            for _ in range(4):
                node._draw_frame()
        self.assertEqual(node._display.begin.call_count, 2)
        self.assertEqual(node._display.cleanup.call_count, 2)
        self.assertEqual(node._display.update.call_count, 1)
        self.assertTrue(node._ready)

    def test_spi_caches_actual_pixels_and_retries_failed_payload(self):
        left = GC9A01(None, None, None, None)
        left.set_window = Mock()
        left._data = Mock()
        right = GC9A01(None, None, None, None)
        right.set_window = Mock()
        right._data = Mock()
        display = DualDisplayController()
        display._left, display._right = left, right
        black = Image.new("RGB", (240, 240), (0, 0, 0))
        same_rgb565 = Image.new("RGB", (240, 240), (1, 1, 1))
        changed = Image.new("RGB", (240, 240), (0, 128, 0))
        display.update(black, black, skip_unchanged=True)
        display.update(black, same_rgb565, skip_unchanged=True)
        self.assertEqual((left._data.call_count, right._data.call_count), (1, 1))
        right._data.side_effect = [OSError("SPI"), None]
        with self.assertRaises(OSError):
            display.update(black, changed, skip_unchanged=True)
        display.update(black, changed, skip_unchanged=True)
        self.assertEqual((left._data.call_count, right._data.call_count), (1, 3))
        right._data.side_effect = None
        display.update(black, changed)
        display.update(black, changed)
        self.assertEqual((left._data.call_count, right._data.call_count), (3, 5))

    def test_launcher_opens_no_voice_or_camera_modules(self):
        restrictions = {
            "robot_eyes.huskylens_gaze_bridge": None,
            "robot_eyes.huskylens_tts_node": None,
            "robot_eyes.voice_command_node": None,
            "vosk": None,
            "piper": None,
        }
        node = Mock()
        ros = Mock()
        fake_ros = {"rclpy": ros, "rclpy.executors": SimpleNamespace(MultiThreadedExecutor=Mock())}
        launch = Path(ros_node.__file__).resolve().parents[1] / "scripts" / "launch_eyes.py"
        spec = importlib.util.spec_from_file_location("eyes_launch_test", launch)
        module = importlib.util.module_from_spec(spec)
        with patch.dict(sys.modules, fake_ros | restrictions), patch("os.environ"), patch("sys.path", sys.path.copy()):
            spec.loader.exec_module(module)
            with patch.object(module, "RobotEyesNode", return_value=node) as factory:
                module.main(["--eyes-only"])
            factory.assert_called_once_with(eyes_only=True)
            ros.spin.assert_called_once_with(node)
            self.assertEqual(node.mock_calls, [call.shutdown(), call.destroy_node()])
            ros.try_shutdown.assert_called_once()

    def test_default_launcher_keeps_all_four_nodes(self):
        node = Mock()
        ros = Mock()
        executor = Mock()
        extras = [("huskylens_gaze_bridge", "HuskyLensGazeBridge"),
                  ("huskylens_tts_node", "HuskyLensTtsNode"),
                  ("voice_command_node", "VoiceCommandNode")]
        set_up = {"rclpy": ros, "rclpy.executors": SimpleNamespace(MultiThreadedExecutor=lambda: executor)}
        other_nodes = []
        for module_name, class_name in extras:
            other = Mock()
            other_nodes.append(other)
            set_up["robot_eyes." + module_name] = SimpleNamespace(**{class_name: Mock(return_value=other)})
        launch = Path(ros_node.__file__).resolve().parents[1] / "scripts" / "launch_eyes.py"
        spec = importlib.util.spec_from_file_location("eyes_launch_default_test", launch)
        module = importlib.util.module_from_spec(spec)
        with patch.dict(sys.modules, set_up), patch("os.environ"), patch("sys.path", sys.path.copy()):
            spec.loader.exec_module(module)
            with patch.object(module, "RobotEyesNode", return_value=node) as factory:
                module.main([])
            factory.assert_called_once_with()
            self.assertEqual(executor.add_node.call_args_list, [call(n) for n in [node] + other_nodes])
            executor.spin.assert_called_once()
            ros.try_shutdown.assert_called_once()
