"""Record only the simulated ROS 2 odometry needed by livo_score.py."""

from pathlib import Path
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data


def main():
    with rclpy.init(), Path("poses.txt").open("x") as output:
        node = rclpy.create_node("livo_score_recorder")
        rows = []

        def record(msg):
            stamp = msg.header.stamp
            t = stamp.sec + 1e-9 * stamp.nanosec
            if not 1000 <= t <= 1021 or (rows and t <= rows[-1]):
                raise ValueError("Expected strictly increasing synthetic timestamps")
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            print(t, p.x, p.y, p.z, q.x, q.y, q.z, q.w, file=output)
            rows.append(t)

        node.create_subscription(Odometry, "/fast_livo/odom", record, qos_profile_sensor_data)
        deadline = time.monotonic() + 120
        while not rows or rows[-1] < 1019.5:
            if time.monotonic() >= deadline:
                raise TimeoutError("Missing or incomplete synthetic replay")
            rclpy.spin_once(node, timeout_sec=0.5)
        node.destroy_node()


if __name__ == "__main__":
    main()
