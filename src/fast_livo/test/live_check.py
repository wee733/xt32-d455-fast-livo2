"""Sample live FAST-LIVO2 outputs without recording images or clouds."""

import argparse
import json
import time

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data as q
from sensor_msgs.msg import Image, PointCloud2
from sensor_msgs_py.point_cloud2 import read_points

parser = argparse.ArgumentParser()
parser.add_argument("--seconds", type=int, default=60)
DURATION = parser.parse_args().seconds
rclpy.init()
n = rclpy.create_node("fast_livo_live_check")
times = {"odom": [], "rgb_img": [], "cloud_registered": []}
poses, points, latency, colored, contrast = [], [], [], [], []


def receive(key, m):
    stamp = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
    if times[key] and stamp <= times[key][-1]:
        raise ValueError(f"{key}: non-increasing stamp")
    times[key].append(stamp)
    if key == "odom":
        p, r = m.pose.pose.position, m.pose.pose.orientation
        pose = np.array([p.x, p.y, p.z, r.x, r.y, r.z, r.w])
        assert np.isfinite(pose).all() and abs(np.linalg.norm(pose[3:]) - 1) < 0.001
        poses.append(pose)
        latency.append(1000 * (time.time() - stamp))
    if key == "cloud_registered":
        a = read_points(m)
        assert all(np.isfinite(a[k]).all() for k in ("x", "y", "z"))
        rgb = a["rgb"].view("u4") & 0xFFFFFF
        colored.append(int(np.count_nonzero(rgb)))
        points.append(len(a))
    if key == "rgb_img":
        assert m.encoding == "bgr8" and (m.width, m.height) == (640, 480)
        contrast.append(float(np.std(np.frombuffer(m.data, np.uint8)[::31])))


subs = [
    n.create_subscription(cls, "/fast_livo/" + key, lambda m, k=key: receive(k, m), q)
    for key, cls in zip(times, (Odometry, Image, PointCloud2))
]
start = time.monotonic()
while time.monotonic() - start < DURATION:
    rclpy.spin_once(n, timeout_sec=0.2)
print("counts", {k: len(v) for k, v in times.items()}, flush=True)
assert min(map(len, times.values())) >= 5


def stats(a):
    return np.round(np.percentile(a, [5, 50, 95]), 4).tolist()


p = np.array(poses)
ang = np.rad2deg(2 * np.arccos(np.minimum(np.abs(p[:, 3:] @ p[0, 3:]), 1)))
print(
    json.dumps(
        {
            "counts": {k: len(v) for k, v in times.items()},
            "hz": {
                k: round((len(t) - 1) / (t[-1] - t[0]), 3) for k, t in times.items()
            },
            "joined": len(set.intersection(*(set(v) for v in times.values()))),
            "stamp_first": times["odom"][0],
            "seconds": times["odom"][-1] - times["odom"][0],
            "latency_ms": stats(latency),
            "points": stats(points),
            "nonblack": stats(colored),
            "rgb_std": stats(contrast),
            "max_position_delta_mm": round(
                float(np.linalg.norm(p[:, :3] - p[0, :3], axis=1).max() * 1000), 3
            ),
            "max_angle_delta_deg": round(float(ang.max()), 4),
            "max_gap_ms": round(1000 * max(np.diff(times["odom"])), 2),
        }
    )
)
n.destroy_node()
rclpy.shutdown()
