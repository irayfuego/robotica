"""Pruebas offline de atención conversacional con reloj y pantalla simulados."""
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from robot_eyes import ros_node
from robot_eyes.eye_renderer import EyeState


class ConversationEyesTest(unittest.TestCase):
    def setUp(self):
        node = object.__new__(ros_node.RobotEyesNode)
        node._conversation_timeout = 60.0
        node._conversation_deadline = 0.0
        node._attention = 0.0
        node._attention_at = 0.0
        node._eyes_only = True
        node._ready = True
        node._display = Mock()
        node._last_frame_state = None
        node._tilt_swap = False
        node._engine = Mock()
        node._renderer = Mock()
        node._log_warn = Mock()
        self.node = node

    def event(self, name, now):
        with patch.object(ros_node.time, 'monotonic', return_value=now), patch.object(
            ros_node, 'HAS_ROS', False
        ):
            self.node._cb_behavior(SimpleNamespace(data=name))

    def test_start_renewal_and_stop_do_not_restart_animation(self):
        self.event('conversation_start', 0.0)
        self.assertAlmostEqual(self.node._update_attention(.20), .5)
        self.assertEqual(self.node._update_attention(.40), 1.0)
        self.event('conversation_start', 50.0)
        self.assertEqual(self.node._conversation_deadline, 110.0)
        self.assertEqual(self.node._update_attention(60.0), 1.0)
        self.event('conversation_stop', 60.0)
        self.assertAlmostEqual(self.node._update_attention(60.2), .5)
        self.assertEqual(self.node._update_attention(60.5), 0.0)
        self.node._engine.play.assert_not_called()
        self.node._engine.cancel_if.assert_not_called()

    def test_missing_stop_expires_monotonically(self):
        self.event('conversation_start', 0.0)
        self.node._update_attention(59.9)
        self.assertLess(self.node._update_attention(60.1), 1.0)
        self.assertEqual(self.node._update_attention(60.6), 0.0)

    def test_voice_animations_and_cancellation_preserve_normal_gaze(self):
        for name in ('listening', 'thinking_loop', 'speaking'):
            self.event(name, 0.0)
            animation = self.node._engine.play.call_args.args[0]
            self.assertEqual(animation.name, name)
            self.assertNotIn('gaze', animation.channels)
        self.event('speaking_stop', 0.0)
        self.node._engine.cancel_if.assert_called_once_with('speaking')

    def test_attention_keeps_expression_blink_and_gaze_and_skips_duplicate(self):
        original = EyeState(gaze_x=.4, upper_lid=.05, pupil_size=.5, eyebrow=.2)
        self.node._engine.get_states.return_value = (original, original)
        self.node._draw_frame()
        self.node._draw_frame(1.0)
        self.node._draw_frame(1.0)
        self.assertEqual(self.node._renderer.render.call_count, 4)
        shown = self.node._renderer.render.call_args.args[0]
        self.assertAlmostEqual(shown.pupil_size, .55)
        self.assertEqual((shown.gaze_x, shown.upper_lid, shown.eyebrow), (.4, .05, .2))
        self.assertEqual(original.pupil_size, .5)
        self.node._draw_frame()
        self.assertEqual(self.node._renderer.render.call_args.args[0], original)
