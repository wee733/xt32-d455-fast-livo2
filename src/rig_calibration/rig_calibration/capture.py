"""Capture a bounded static scene for ROS 2 direct_visual_lidar_calibration."""
from collections import defaultdict
import json
from pathlib import Path
import re
import tempfile
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import serialize_message
from rclpy.time import Time
import rosbag2_py as bag
from sensor_msgs.msg import CameraInfo, Image, Imu, PointCloud2
from sensor_msgs_py.point_cloud2 import read_points
from tf2_ros import Buffer, TransformListener

from .export import transform

TOPICS = {
    'cloud': ('/lidar_points', PointCloud2, 'hesai_lidar'),
    'rgb': ('/camera/camera/color/image_raw', Image, 'camera_color_optical_frame'),
    'info': ('/camera/camera/color/camera_info', CameraInfo, 'camera_color_optical_frame'),
    'imu': ('/camera/camera/imu', Imu, 'camera_imu_optical_frame'),
}


def stamp(msg):
    return msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec


def check_time(t, now):
    if t <= 0 or abs(now - t) >= 500_000_000:
        raise ValueError('Stale or future timestamp')


def scan(msg):
    p = read_points(msg)
    ts = p['timestamp']
    if ts.dtype != np.float64 or p['ring'].dtype != np.uint16 or p['intensity'].dtype != np.float32:
        raise TypeError('Unexpected XT32 point fields')
    if not np.isfinite(ts).all() or not np.isfinite(p['intensity']).all():
        raise ValueError('Invalid XT32 measurements')
    if len(p) == 0 or not np.array_equal(np.unique(p['ring']), np.arange(32)):
        raise ValueError('Missing XT32 rings')
    if not all(np.isfinite(p[k]).all() for k in 'xyz') or np.count_nonzero(p['x']) < 1000:
        raise ValueError('Invalid point cloud')
    dt = np.diff(ts)
    span = (ts[-1] - ts[0]) * 1000
    if (dt < 0).any() or abs(ts[0] - stamp(msg) * 1e-9) > 0.005 or not 80 < span < 120:
        raise ValueError('Invalid scan timing or point order')
    return [len(ts), int(np.count_nonzero(dt)) + 1, float(span), float(dt.max() * 1000)]


def write_bag(path, records):
    writer = bag.SequentialWriter()
    writer.open(bag.StorageOptions(uri=str(path), storage_id='mcap'), bag.ConverterOptions('', ''))
    try:
        for i, kind in enumerate(records, 1):
            name, cls, _ = TOPICS[kind]
            writer.create_topic(bag.TopicMetadata(id=i, name=name,
                                type='sensor_msgs/msg/' + cls.__name__, serialization_format='cdr'))
        ordered = [(k, m) for k, msgs in records.items() for m in msgs]
        for kind, msg in sorted(ordered, key=lambda item: stamp(item[1])):
            writer.write(TOPICS[kind][0], serialize_message(msg), stamp(msg))
    finally:
        writer.close()


class Capture(Node):
    def __init__(self):
        super().__init__('rig_capture')
        self.root = Path(self.declare_parameter('directory', 'calibration').value)
        self.scene = self.declare_parameter('scene', '').value
        if not re.fullmatch(r'[A-Za-z0-9_-]{1,64}', self.scene):
            raise ValueError('Provide -p scene:=s01 with a unique scene name')
        self.dest = self.root / 'bags' / self.scene
        self.report = self.root / 'reports' / (self.scene + '.json')
        if self.dest.exists() or self.report.exists():
            raise FileExistsError(self.scene)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.data = defaultdict(list)
        self.delay = defaultdict(list)
        for kind, (topic, cls, _) in TOPICS.items():
            self.create_subscription(cls, topic, lambda m, k=kind: self.receive(k, m),
                                     qos_profile_sensor_data)

    def receive(self, kind, msg):
        now = self.get_clock().now().nanoseconds
        t = stamp(msg)
        check_time(t, now)
        if msg.header.frame_id != TOPICS[kind][2]:
            raise ValueError(f'Wrong frame for {kind}')
        rows = self.data[kind]
        if rows and t <= stamp(rows[-1]):
            raise ValueError(f'Non-increasing {kind} stamp')
        if kind == 'imu':
            a, w = msg.linear_acceleration, msg.angular_velocity
            if not np.isfinite([a.x, a.y, a.z, w.x, w.y, w.z]).all():
                raise ValueError('Invalid IMU data')
            if np.linalg.norm([w.x, w.y, w.z]) > 0.10:
                raise ValueError('Angular motion detected. Keep the rig stationary.')
        if kind == 'rgb' and (msg.encoding, msg.width, msg.height, len(msg.data)) != (
                'rgb8', 640, 480, 640 * 480 * 3):
            raise ValueError('Expected 640x480 RGB8')
        if len(rows) >= {'cloud': 24, 'rgb': 72, 'info': 72, 'imu': 480}[kind]:
            raise TimeoutError(f'Incomplete scene, received {dict((k,len(v)) for k,v in self.data.items())}')
        rows.append(msg)
        self.delay[kind].append((now - t) * 1e-6)

    def collect(self):
        deadline = time.monotonic() + 10
        while len(self.data['cloud']) < 12 or len(self.data['imu']) < 180:
            if time.monotonic() >= deadline:
                raise TimeoutError('Missing sensor streams')
            rclpy.spin_once(self, timeout_sec=0.1)
        clouds = self.data['cloud'][1:11]
        scans = np.array([scan(m) for m in clouds])
        imu = self.data['imu']
        rgb = self.data['rgb']
        info = {stamp(m): m for m in self.data['info']}
        if len(rgb) < 25 or np.max(np.diff([stamp(m) for m in imu])) > 25_000_000:
            raise ValueError('Image or IMU data missing')
        center = stamp(clouds[5])
        image = min((m for m in rgb if stamp(m) in info), key=lambda m: abs(stamp(m) - center))
        ci = info[stamp(image)]
        if (abs(stamp(image) - center) > 25_000_000 or
                not stamp(imu[0]) < center < stamp(imu[-1]) or
                max(np.diff([stamp(m) for m in clouds])) > 150_000_000):
            raise ValueError('Insufficient timestamp overlap')
        if ((ci.width, ci.height, ci.distortion_model, len(ci.d)) != (640, 480, 'plumb_bob', 5)
                or not np.isfinite([*ci.k, *ci.d]).all() or min(ci.k[0], ci.k[4]) <= 0):
            raise ValueError('Invalid CameraInfo')
        tx = self.tf.lookup_transform(imu[0].header.frame_id, ci.header.frame_id, Time()).transform
        p, q = tx.translation, tx.rotation
        pose = [p.x, p.y, p.z, q.x, q.y, q.z, q.w]
        transform(pose)
        stats = {
            'scene': self.scene, 'frames': {k: v[2] for k, v in TOPICS.items()},
            'K': list(ci.k), 'D': list(ci.d), 'imu_from_color': pose,
            'scan_medians': dict(zip(['points', 'unique_times', 'span_ms', 'max_gap_ms'],
                                     np.median(scans, axis=0).tolist())),
            'image_minus_middle_scan_header_ms': (stamp(image) - center) * 1e-6,
            'median_arrival_minus_header_ms': {k: float(np.median(v)) for k, v in self.delay.items()},
            'imu_samples': len(imu), 'hardware_sync_verified': False,
        }
        self.dest.parent.mkdir(parents=True, exist_ok=True)
        self.report.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=self.root) as tmp:
            staged = Path(tmp) / self.scene
            write_bag(staged, {'cloud': clouds, 'rgb': [image], 'info': [ci], 'imu': imu})
            with self.report.open('x') as f:
                json.dump(stats, f, allow_nan=False, indent=2)
            staged.rename(self.dest)
        print(json.dumps(stats, allow_nan=False, indent=2))


def main():
    rclpy.init()
    try:
        node = Capture()
        try:
            node.collect()
        finally:
            node.destroy_node()
    finally:
        rclpy.try_shutdown()
