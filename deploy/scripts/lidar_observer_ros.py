"""Adaptador ROS de observacion local. No crea publicadores."""
import argparse
import json
import os
import time

from lidar_observer import Observer


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("follow", "watch"), default="follow")
    args = parser.parse_args()
    # Fijar antes de importar rclpy y crear el contexto.
    os.environ["ROS_DOMAIN_ID"] = "77"
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    os.environ.pop("ROS_STATIC_PEERS", None)
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan

    rclpy.init(args=[])
    node = rclpy.create_node("lidar_observer_offline")
    observer = Observer(args.mode)
    last = [None]
    def report(result):
        print(json.dumps(result, allow_nan=False), flush=True)
    def receive(msg):
        now = node.get_clock().now().nanoseconds / 1e9
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        last[0] = time.monotonic()
        report(observer.update(msg.ranges, msg.angle_min, msg.angle_increment,
                               msg.range_min, msg.range_max, stamp, now))
    def watchdog():
        if last[0] is None or time.monotonic()-last[0] > observer.max_age:
            report(observer.abstain("no_scan"))
    node.create_subscription(LaserScan, "/scan", receive, qos_profile_sensor_data)
    node.create_timer(0.25, watchdog)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
