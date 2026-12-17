#!/usr/bin/env python3
"""
ros_node.py -- ROS 2 node for robot eyes.

Subscriptions:
  /robot_eyes/behavior      (std_msgs/String)     -- behavior name
  /robot_eyes/gaze          (geometry_msgs/Point) -- persistent gaze target [-1,1]
                                                     (eyes ease toward it smoothly)
  /robot_eyes/emotion       (std_msgs/String)     -- emotion name (from HuskyLens)
  /robot_eyes/face_position (geometry_msgs/Point) -- normalised face position
  /robot_eyes/pupil_size    (std_msgs/Float32)    -- pupil dilation [0,1]
  /robot_eyes/iris_color    (std_msgs/ColorRGBA)  -- iris color
  /robot/say                (std_msgs/String)     -- speak text; local espeak-ng
                                                     only if tts_local=true (the
                                                     robot speaker is on the
                                                     HuskyLens, see huskylens_tts_node)

Publications:
  /robot_eyes/state  (std_msgs/String) -- active behavior name
  /robot_eyes/ready  (std_msgs/Bool)   -- display initialised

Services:
  /robot_eyes/play_behavior (std_srvs/Trigger) -- demo blink

Parameters:
  fps, sim_mode, auto_idle, iris_color, background, display_config,
  emotion_timeout
"""

from dataclasses import replace
import math
import subprocess
import time
import threading
import random

try:
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String, Bool, Float32, ColorRGBA
    from std_srvs.srv import Trigger
    from geometry_msgs.msg import Point
    HAS_ROS = True
except ImportError:
    HAS_ROS = False
    print('[WARN] rclpy not found -- running in simulation mode.')

from .eye_renderer import EyeRenderer, EyeState
from .animation_engine import (AnimationEngine, Animation, Keyframe,
                               EasingType, lerp_state)
from .behaviors import BehaviorLibrary, BEHAVIOR_MAP, EMOTION_STATES
from .display_driver import DualDisplayController

# ---- Emotion name -> animation factory (ALL HuskyLens algo=13 outputs) ------
EMOTION_MAP = {
    'neutral':    BehaviorLibrary.neutral,
    'happy':      BehaviorLibrary.happy,
    'sad':        BehaviorLibrary.sad,
    'surprised':  BehaviorLibrary.surprised,
    'angry':      BehaviorLibrary.angry,
    'confused':   BehaviorLibrary.confused,
    'suspicious': BehaviorLibrary.suspicious,
    'tired':      BehaviorLibrary.tired,
    'love':       BehaviorLibrary.love,
    'sleeping':   BehaviorLibrary.sleeping_loop,
    'bored':      BehaviorLibrary.tired,
}

# Default seconds without an emotion update before auto-resetting to neutral
_EMOTION_TIMEOUT = 8.0
_CONVERSATION_TIMEOUT = 60.0
_CONVERSATION_FADE = 0.40
_ATTENTION_PUPIL_GAIN = 0.10
_EYES_ONLY_MAX_FPS = 15


class RobotEyesNode(Node if HAS_ROS else object):

    def __init__(self, *, eyes_only=False):
        if HAS_ROS:
            super().__init__('robot_eyes_node')
            self._declare_params()
            fps        = self.get_parameter('fps').value
            sim_mode   = self.get_parameter('sim_mode').value
            auto_idle  = self.get_parameter('auto_idle').value
            bg_color   = self.get_parameter('background').value
            iris_color = self.get_parameter('iris_color').value
            emo_tout   = self.get_parameter('emotion_timeout').value
            conv_tout  = self.get_parameter('conversation_timeout').value
            tts_voice  = self.get_parameter('tts_voice').value
            tts_speed  = self.get_parameter('tts_speed').value
            tts_local  = self.get_parameter('tts_local').value
            tilt_swap  = self.get_parameter('tilt_swap').value
        else:
            fps        = 30
            sim_mode   = True
            auto_idle  = True
            bg_color   = [10, 10, 15]
            iris_color = [60, 120, 200]
            emo_tout   = _EMOTION_TIMEOUT
            conv_tout  = _CONVERSATION_TIMEOUT
            tts_voice  = 'es'
            tts_speed  = 130
            tts_local  = False
            tilt_swap  = False

        if not math.isfinite(conv_tout) or conv_tout <= 0:
            raise ValueError('conversation_timeout debe ser positivo y finito')
        self._conversation_timeout = conv_tout
        self._conversation_deadline = 0.0
        self._attention = 0.0
        self._attention_at = time.monotonic()

        self._eyes_only       = eyes_only
        self._last_frame_state = None
        self._display_retry_at = 0.0
        self._display_retry_delay = 1.0   # 1, 2, 4... s entre reintentos, hasta 30 s
        if eyes_only:
            fps = min(_EYES_ONLY_MAX_FPS, max(1, fps))

        self._fps             = fps
        self._sim_mode        = sim_mode
        self._auto_idle       = auto_idle
        self._emotion_timeout = emo_tout
        self._tts_voice       = tts_voice
        self._tts_speed       = str(tts_speed)
        self._tts_local       = tts_local and not eyes_only  # play espeak-ng on the Pi's own audio out
        self._tilt_swap       = bool(tilt_swap)
        self._tts_lock        = threading.Lock()
        self._tts_proc        = None   # current espeak-ng subprocess

        self._renderer = EyeRenderer(background_color=tuple(bg_color))
        self._engine   = AnimationEngine(fps=fps)
        self._engine._base_left.iris_color  = tuple(iris_color)
        self._engine._base_right.iris_color = tuple(iris_color)

        # Neutral expression keeps the configured/last-set iris color
        # (a plain EyeState() would reset it to the hardcoded default blue)
        self._neutral_state = EyeState(iris_color=tuple(iris_color))

        # Track when the last emotion arrived to auto-reset to neutral
        self._last_emotion_time = 0.0
        self._current_emotion   = 'neutral'

        # Display
        self._display = None
        self._ready   = False
        if not sim_mode:
            display_cfg = {
                'spi_bus':   self.get_parameter('display_config.spi_bus').value,
                'dc_pin':    self.get_parameter('display_config.dc_pin').value,
                'rst_pin':   self.get_parameter('display_config.rst_pin').value,
                'bl_pin':    self.get_parameter('display_config.bl_pin').value,
                'spi_speed': self.get_parameter('display_config.spi_speed').value,
                'rotation':  self.get_parameter('display_config.rotation').value,
            } if HAS_ROS else {}
            self._display = DualDisplayController(config=display_cfg)
            try:
                self._display.begin()
                self._ready = True
            except Exception as e:
                self._log_error('Display init failed: %s' % e)
                if eyes_only:
                    self._display_retry_at = time.monotonic() + 1.0
        else:
            self._ready = True
            self._log_info('Running in simulation mode -- no real displays.')

        if HAS_ROS:
            self._pub_state = self.create_publisher(String, '/robot_eyes/state', 1)
            self._pub_ready = self.create_publisher(Bool,   '/robot_eyes/ready', 1)

            ready_msg = Bool(); ready_msg.data = self._ready
            self._pub_ready.publish(ready_msg)

            self.create_subscription(String,    '/robot_eyes/behavior',      self._cb_behavior,   10)
            self.create_subscription(Point,     '/robot_eyes/gaze',          self._cb_gaze,       10)
            self.create_subscription(String,    '/robot_eyes/emotion',       self._cb_emotion,    10)
            self.create_subscription(Point,     '/robot_eyes/face_position', self._cb_face,       10)
            self.create_subscription(Float32,   '/robot_eyes/pupil_size',    self._cb_pupil,      10)
            self.create_subscription(ColorRGBA, '/robot_eyes/iris_color',    self._cb_iris_color, 10)
            if not eyes_only:
                self.create_subscription(String, '/robot/say', self._cb_say, 10)

            self.create_service(Trigger, '/robot_eyes/play_behavior', self._srv_play)

        self._idle_last     = time.time()
        self._idle_interval = random.uniform(6.0, 15.0)
        self._running       = True
        self._engine.start()
        self._display_thread = threading.Thread(target=self._display_loop, daemon=True)
        self._display_thread.start()

        self._log_info('RobotEyes node ready.')

    # ---------------------------------------------------------------- params

    def _declare_params(self):
        self.declare_parameter('fps',             30)
        self.declare_parameter('sim_mode',        False)
        self.declare_parameter('auto_idle',       True)
        self.declare_parameter('iris_color',      [60, 120, 200])
        self.declare_parameter('background',      [10, 10, 15])
        # Pines/SPI del display. Se declaran como subparametros para que el
        # bloque anidado display_config: del YAML se aplique de verdad
        # (declarar 'display_config' como escalar lo dejaba siempre vacio y el
        # driver caia en sus DEFAULT_CONFIG, ignorando el YAML).
        self.declare_parameter('display_config.spi_bus',   0)
        self.declare_parameter('display_config.dc_pin',    25)
        self.declare_parameter('display_config.rst_pin',   27)
        self.declare_parameter('display_config.bl_pin',    18)
        self.declare_parameter('display_config.spi_speed', 40_000_000)
        self.declare_parameter('display_config.rotation',  0)   # 180 si van al reves
        self.declare_parameter('emotion_timeout', _EMOTION_TIMEOUT)
        self.declare_parameter('conversation_timeout', _CONVERSATION_TIMEOUT)
        self.declare_parameter('tts_voice',       'es')
        self.declare_parameter('tts_speed',       130)
        # Speak through the Pi's own audio jack/HDMI. Off by default: the robot's
        # speaker lives on the HuskyLens, driven by huskylens_tts_node.
        self.declare_parameter('tts_local',       False)
        # The lid tilt (angry "V" / sad droop) is mirrored between both eyes.
        # If, due to how the displays are physically mounted, the tilt looks
        # inverted (angry reads as sad), set tilt_swap: true instead of rewiring.
        self.declare_parameter('tilt_swap',       False)

    # --------------------------------------------------------------- logging

    def _log_info(self, msg):
        (self.get_logger().info if HAS_ROS else lambda m: print('[INFO]', m))(msg)

    def _log_warn(self, msg):
        (self.get_logger().warn if HAS_ROS else lambda m: print('[WARN]', m))(msg)

    def _log_error(self, msg):
        (self.get_logger().error if HAS_ROS else lambda m: print('[ERR] ', m))(msg)

    # -------------------------------------------------------------- callbacks

    def _cb_behavior(self, msg):
        name = msg.data.strip().lower()
        if name == 'conversation_start':
            self._conversation_deadline = time.monotonic() + self._conversation_timeout
        elif name == 'conversation_stop':
            self._conversation_deadline = 0.0
        else:
            self._play_by_name(name)

    def _cb_gaze(self, msg):
        # Persistent gaze target; the engine eases toward it (smooth pursuit)
        self._engine.set_base_gaze(float(msg.x), float(msg.y))

    def _cb_emotion(self, msg):
        # Accepts "name" or "name:intensity" (e.g. "happy:0.4"); intensity in
        # [0,1] blends between neutral and the full expression.
        name = msg.data.strip().lower()
        intensity = 1.0
        if ':' in name:
            name, _, frac = name.partition(':')
            name = name.strip()
            try:
                intensity = max(0.0, min(1.0, float(frac)))
            except ValueError:
                intensity = 1.0

        factory = EMOTION_MAP.get(name)
        if not factory:
            self._log_warn('Unknown emotion: %s' % name)
            return

        # Play the transition animation and persist the expression into the
        # base state so it survives blinks and idle glances
        if name == 'neutral' or intensity < 0.05:
            # Reset to neutral, keeping the configured iris color
            self._engine.play(self._make_neutral_anim())
            self._engine.set_base_expression(self._neutral_state)
            name = 'neutral'
        elif intensity < 0.97:
            # Partial emotion: blend neutral -> full state by intensity
            target_full = EMOTION_STATES.get(name)
            if target_full is None:
                self._engine.play(factory())
            else:
                blended = lerp_state(self._neutral_state, target_full,
                                     intensity, EasingType.LINEAR)
                kf = [Keyframe(blended, 0.30, EasingType.EASE_OUT)]
                self._engine.play(Animation('emotion_' + name,
                                            left_keyframes=kf,
                                            channels=self._EXPR_CHANNELS))
                self._engine.set_base_expression(blended)
        else:
            self._engine.play(factory())
            target_state = EMOTION_STATES.get(name)
            if target_state:
                self._engine.set_base_expression(target_state)

        self._current_emotion   = name
        self._last_emotion_time = time.time()

    def _cb_face(self, msg):
        gx =  float(msg.x) * 0.7
        gy = -float(msg.y) * 0.5
        self._engine.set_base_gaze(gx, gy)

    def _cb_pupil(self, msg):
        v = float(msg.data)
        self._engine._base_left.pupil_size  = v
        self._engine._base_right.pupil_size = v

    def _cb_iris_color(self, msg):
        color = (int(msg.r * 255), int(msg.g * 255), int(msg.b * 255))
        self._engine._base_left.iris_color  = color
        self._engine._base_right.iris_color = color
        # The externally-set color becomes the new neutral color too
        self._neutral_state.iris_color = color

    def _srv_play(self, _req, response):
        self._engine.play(BehaviorLibrary.blink())
        response.success = True
        response.message = 'Playing blink'
        return response

    def _cb_say(self, msg):
        """Speak text via local espeak-ng TTS (non-blocking, interrupts previous speech).

        Only active when the `tts_local` parameter is true. By default the robot
        speaks through the HuskyLens speaker (see huskylens_tts_node), so this
        local path stays off to avoid double audio on the Pi's own jack/HDMI."""
        if not self._tts_local:
            return
        text = msg.data.strip()
        if not text:
            return
        self._log_info('TTS say (local): "%s"' % text)
        threading.Thread(target=self._say, args=(text,), daemon=True).start()

    def _say(self, text):
        """Run espeak-ng in a background thread. Kills any ongoing speech first."""
        with self._tts_lock:
            if self._tts_proc and self._tts_proc.poll() is None:
                self._tts_proc.kill()
            try:
                self._tts_proc = subprocess.Popen(
                    ['espeak-ng', '-v', self._tts_voice, '-s', self._tts_speed, text],
                    stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL
                )
                self._tts_proc.wait(timeout=30)
            except Exception as e:
                self._log_error('TTS error: %s' % e)

    # --------------------------------------------------------------- helpers

    # Expression-only channels: relax the face without recentering the gaze
    _EXPR_CHANNELS = frozenset({'lids', 'pupil', 'iris', 'squint', 'eyebrow',
                                'overlay'})

    def _make_neutral_anim(self):
        """Neutral transition built from the node's own neutral state,
        so it never flashes the hardcoded default iris color."""
        kf = [Keyframe(self._neutral_state, 0.35, EasingType.EASE_IN_OUT)]
        return Animation('neutral', left_keyframes=kf,
                         channels=self._EXPR_CHANNELS)

    def _play_by_name(self, name):
        # "<anim>_stop" cancels a looping animation of that name (e.g. the TTS
        # node publishes speaking / speaking_stop around each utterance).
        if name.endswith('_stop'):
            self._engine.cancel_if(name[:-5])
            return
        factory = BEHAVIOR_MAP.get(name)
        if factory:
            anim = self._make_neutral_anim() if name == 'neutral' else factory()
            if name in ('thinking_loop', 'speaking'):
                # Keep the normal gaze target while the conversational animations run.
                anim = replace(anim, channels=anim.channels - {'gaze'})
            self._engine.play(anim)
            if HAS_ROS:
                msg = String(); msg.data = name
                self._pub_state.publish(msg)
        else:
            self._log_warn('Unknown behavior: "%s"' % name)

    # ------------------------------------------------------------- main loop

    def _display_loop(self):
        dt = 1.0 / self._fps
        frame_clock = time.monotonic if self._eyes_only else time.time
        while self._running:
            t0  = frame_clock()
            now = time.time()

            attention = self._update_attention(time.monotonic())
            self._draw_frame(attention)

            if self._auto_idle:
                # Idle gaze movements (separate from blink; blink handled in engine)
                if now - self._idle_last > self._idle_interval:
                    self._idle_last     = now
                    self._idle_interval = random.uniform(6.0, 18.0)
                    if not attention and self._engine._current_anim is None:
                        self._engine.play(BehaviorLibrary.random_behavior())

                # Emotion timeout: without updates, fade back to neutral
                if (self._current_emotion != 'neutral'
                        and (not attention or self._engine._current_anim is None)
                        and self._last_emotion_time > 0
                        and now - self._last_emotion_time > self._emotion_timeout):
                    self._current_emotion = 'neutral'
                    self._engine.set_base_expression(self._neutral_state)
                    self._engine.play(self._make_neutral_anim())

            elapsed = frame_clock() - t0
            sleep_t = dt - elapsed
            if sleep_t > 0:
                time.sleep(sleep_t)

    def _update_attention(self, now):
        elapsed = max(0.0, now - self._attention_at)
        self._attention_at = now
        step = elapsed / _CONVERSATION_FADE
        if now < self._conversation_deadline:
            self._attention = min(1.0, self._attention + step)
        else:
            self._attention = max(0.0, self._attention - step)
        return self._attention

    def _draw_frame(self, attention=0.0):
        if self._eyes_only and self._display and not self._ready:
            if time.monotonic() < self._display_retry_at:
                return
            try:
                self._display.cleanup()
                self._display.begin()
            except Exception as exc:
                self._display_retry_at = time.monotonic() + self._display_retry_delay
                self._log_error('Display init retry failed (siguiente en %.0f s): %s'
                                % (self._display_retry_delay, exc))
                self._display_retry_delay = min(30.0, self._display_retry_delay * 2.0)
                return
            self._ready = True
            if HAS_ROS:
                ready_msg = Bool(); ready_msg.data = True
                self._pub_ready.publish(ready_msg)

        states = self._engine.get_states()
        if attention:
            # Add attention to the rendered pupil without mutating engine state.
            strength = attention * _ATTENTION_PUPIL_GAIN
            states = tuple(replace(state, pupil_size=state.pupil_size
                                   + (1.0 - state.pupil_size) * strength)
                           for state in states)
        if self._eyes_only and states == self._last_frame_state:
            # The renderer uses time directly for animated overlays and spirals.
            if not any(state.overlay or state.pupil_style == 'spiral' for state in states):
                return

        # Mirror lid tilt so that both inner corners move together.
        left_img = self._renderer.render(states[0], mirror=self._tilt_swap)
        right_img = self._renderer.render(states[1], mirror=not self._tilt_swap)

        if self._display and self._ready:
            try:
                self._display.update(left_img, right_img, skip_unchanged=self._eyes_only)
            except Exception as exc:
                print('[ERR] Display update: %s' % exc)
                # Repaint on the next tick, even if the state returns to the last frame.
                self._last_frame_state = None
                return

        if self._eyes_only:
            self._last_frame_state = states

    def shutdown(self):
        self._running = False
        self._engine.stop()
        # Esperar a que el hilo de pantalla termine su fotograma (como mucho 2 s,
        # por si el SPI se bloquea) para que no pinte encima del negro.
        thread = getattr(self, '_display_thread', None)
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=2.0)
        if self._display:
            if self._ready:
                # La retroiluminacion va directa a VCC (bl_pin -1, GPIO18 es del
                # I2S): sin esto las pantallas se quedan con el ultimo fotograma.
                try:
                    self._display.fill_both((0, 0, 0))
                except Exception as e:
                    self._log_error('No se pudieron poner en negro las pantallas: %s' % e)
            self._display.cleanup()
        self._log_info('RobotEyes shutdown complete.')


def main(args=None):
    if not HAS_ROS:
        node = RobotEyesNode()
        try:
            while True: time.sleep(0.1)
        except KeyboardInterrupt:
            pass
        node.shutdown()
        return

    rclpy.init(args=args)
    node = RobotEyesNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
