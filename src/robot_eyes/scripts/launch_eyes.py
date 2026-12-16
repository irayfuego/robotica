#!/usr/bin/env python3
"""
launch_eyes.py -- arranque directo desde systemd
Lanza robot_eyes_node, huskylens_gaze_bridge, huskylens_tts_node y
voice_command_node en el mismo proceso usando MultiThreadedExecutor.
Los parametros se cargan desde config/robot_eyes_params.yaml via --params-file.
"""
import argparse
import os
import sys

# Entorno ROS 2 (en el Pi). Va antes de importar/lanzar nada de ROS.
os.environ.setdefault("ROS_DOMAIN_ID", "0")
# Descubrimiento solo local con perfil Fast DDS (SHM + UDP en 127.0.0.1); ver deploy/config/fastdds_local.xml.
# ROS_AUTOMATIC_DISCOVERY_RANGE anularia el perfil (rmw añade sus transportes), asi que se quita.
os.environ.pop("ROS_AUTOMATIC_DISCOVERY_RANGE", None)
os.environ.setdefault("FASTRTPS_DEFAULT_PROFILES_FILE", "/home/mimavi/robotica_ws/deploy/config/fastdds_local.xml")
os.environ.setdefault("ROS_STATIC_PEERS", "127.0.0.1")  # unicast por loopback
os.environ.pop("ROS_LOCALHOST_ONLY", None)

sys.path.insert(0, "/home/mimavi/robotica_ws/install/robot_eyes/lib/python3.12/site-packages")

import rclpy
from rclpy.executors import MultiThreadedExecutor
try:
    from rclpy.executors import ExternalShutdownException
except ImportError:  # rclpy simulado en las pruebas offline
    class ExternalShutdownException(Exception):
        pass
from robot_eyes.ros_node import RobotEyesNode

PARAMS_FILE = "/home/mimavi/robotica_ws/src/robot_eyes/config/robot_eyes_params.yaml"


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument("--eyes-only", action="store_true",
                        help="Lanza solo los ojos con un máximo de 15 FPS")
    args = parser.parse_args(argv)
    if args.eyes_only:
        _run_eyes_only()
        return

    from robot_eyes.huskylens_gaze_bridge import HuskyLensGazeBridge
    from robot_eyes.huskylens_tts_node import HuskyLensTtsNode
    from robot_eyes.voice_command_node import VoiceCommandNode

    rclpy.init(args=["--ros-args", "--params-file", PARAMS_FILE])

    eyes_node    = RobotEyesNode()
    bridge_node  = HuskyLensGazeBridge()
    tts_node     = HuskyLensTtsNode()
    voice_node   = VoiceCommandNode()

    executor = MultiThreadedExecutor()
    executor.add_node(eyes_node)
    executor.add_node(bridge_node)
    executor.add_node(tts_node)
    executor.add_node(voice_node)

    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # Ctrl+C o SIGTERM de systemd
    finally:
        eyes_node.shutdown()
        tts_node.shutdown()
        voice_node.shutdown()
        eyes_node.destroy_node()
        bridge_node.destroy_node()
        tts_node.destroy_node()
        voice_node.destroy_node()
        rclpy.try_shutdown()


def _run_eyes_only():
    rclpy.init(args=["--ros-args", "--params-file", PARAMS_FILE])
    node = None
    try:
        node = RobotEyesNode(eyes_only=True)
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # Ctrl+C o SIGTERM
    finally:
        try:
            if node is not None:
                try:
                    node.shutdown()
                finally:
                    node.destroy_node()
        finally:
            rclpy.try_shutdown()


if __name__ == "__main__":
    main()
