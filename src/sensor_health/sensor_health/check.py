"""Collect live XT32 and D455 statistics for a bounded interval."""
import json
import math
import time

import numpy as np
import rclpy
from hesai_ros_driver.msg import LossPacket
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, Imu, PointCloud2


RATES = {'points': 10, 'color': 30, 'depth': 30, 'infra1': 30, 'infra2': 30, 'imu': 200}
ENCODING = {'color': 'rgb8', 'depth': '16UC1', 'infra1': 'mono8', 'infra2': 'mono8'}


def sample(key, msg):
    if key == 'imu':
        a, g = msg.linear_acceleration, msg.angular_velocity
        if not all(map(math.isfinite, (a.x, a.y, a.z, g.x, g.y, g.z))):
            raise ValueError('Nonfinite IMU data')
        return math.hypot(a.x, a.y, a.z)
    if key == 'points':
        offsets = {field.name: field.offset for field in msg.fields}
        xyz = np.stack([
            np.ndarray((msg.height, msg.width), dtype='<f4', buffer=msg.data,
                       offset=offsets[axis], strides=(msg.row_step, msg.point_step))
            for axis in 'xyz'])
        valid = np.isfinite(xyz).all(axis=0) & (np.square(xyz).sum(axis=0) > 0)
        return int(valid.sum())
    if key == 'depth':
        depth = np.frombuffer(msg.data, dtype='<u2')
        return float(np.count_nonzero(depth) / depth.size)
    return float(np.std(np.frombuffer(msg.data, dtype=np.uint8)[::16]))


class SensorCheck(Node):
    def __init__(self):
        super().__init__('sensor_health')
        self.duration = self.declare_parameter('duration_s', 30).value
        if not 5 <= self.duration <= 600:
            raise ValueError('duration_s must be 5 to 600 seconds')
        self.frames = {}
        self.info = set()
        self.packets = []
        self.stamps = {key: [] for key in RATES}
        self.samples = {key: [] for key in RATES}
        self.listen(PointCloud2, 'lidar_points', lambda m: self.observe('points', m))
        self.listen(LossPacket, 'lidar_packets_loss', self.packet_count)
        self.listen(Imu, 'camera/camera/imu', lambda m: self.observe('imu', m))
        for key in ENCODING:
            suffix = 'image_raw' if key == 'color' else 'image_rect_raw'
            topic = f'camera/camera/{key}/'
            self.listen(Image, topic + suffix, lambda m, k=key: self.observe(k, m))
            self.listen(CameraInfo, topic + 'camera_info', lambda m, k=key: self.calibration(k, m))

    def listen(self, msg_type, topic, callback):
        self.create_subscription(msg_type, topic, callback, qos_profile_sensor_data)

    def packet_count(self, msg):
        self.packets.append((msg.total_packet_count, msg.total_packet_loss_count))

    def calibration(self, key, msg):
        if (msg.width, msg.height) != (640, 480) or not (msg.k[0] > 0 and msg.k[4] > 0):
            raise ValueError(f'{key} camera intrinsics missing')
        self.info.add(key)

    def observe(self, key, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if not msg.header.frame_id or stamp <= 0:
            raise ValueError(f'{key} invalid header')
        if key in ENCODING and (msg.width, msg.height, msg.encoding) != (640, 480, ENCODING[key]):
            raise ValueError(f'{key} unexpected image format')
        if key != 'imu':
            stride = msg.row_step if key == 'points' else msg.step
            if not stride or len(msg.data) != msg.height * stride:
                raise ValueError(f'{key} invalid payload length')
        self.frames[key] = msg.header.frame_id
        if key == 'imu' or len(self.stamps[key]) % RATES[key] == 0:
            self.samples[key].append(sample(key, msg))
        self.stamps[key].append(stamp)

    def measure(self):
        deadline = time.monotonic() + 15
        while not (all(self.stamps.values()) and len(self.info) == 4 and self.packets):
            if time.monotonic() > deadline:
                raise TimeoutError(f'Missing streams {set(RATES) - self.frames.keys()}, '
                                   f'missing info {set(ENCODING) - self.info}, '
                                   f'packet counters present {bool(self.packets)}')
            rclpy.spin_once(self, timeout_sec=0.2)
        for key in RATES:
            self.stamps[key].clear()
            self.samples[key].clear()
        first, initial_loss = self.packets[-1]
        start = time.monotonic()
        while time.monotonic() - start < self.duration:
            rclpy.spin_once(self, timeout_sec=0.1)
        duration = time.monotonic() - start
        now = self.get_clock().now().nanoseconds * 1e-9
        last, total_loss = self.packets[-1]
        result = {'duration_s': round(duration, 3), 'camera_info': sorted(self.info),
                  'packets': last - first, 'lost': total_loss - initial_loss,
                  'total_lost': total_loss, 'streams': {}, 'issues': []}
        if last <= first or total_loss != initial_loss:
            result['issues'].append('udp_loss_or_counter_reset')
        for key in RATES:
            stats, ok = evaluate(key, self.stamps[key], self.samples[key], duration, now)
            result['streams'][key] = dict(frame=self.frames[key], **stats)
            if not ok:
                result['issues'].append(key)
        return result


def evaluate(key, stamps, samples, duration, now):
    if len(stamps) < 2:
        return {'messages': len(stamps)}, False
    gaps = np.diff(stamps)
    hz = len(stamps) / duration
    age = now - stamps[-1]
    stats = {
        'messages': len(stamps), 'hz': round(hz, 2),
        'max_stamp_gap_ms': round(float(max(gaps)) * 1000, 2),
        'non_increasing': int((gaps <= 0).sum()), 'last_age_s': round(age, 3),
        'sample_min_median_max': [round(float(x), 4) for x in
                                  (min(samples), np.median(samples), max(samples))],
    }
    ok = (min(gaps) > 0 and max(gaps) <= 0.5 and hz >= 0.9 * RATES[key]
          and -0.5 < age < 0.5 and min(samples) > 0 and np.isfinite(samples).all())
    return stats, ok


def main():
    with rclpy.init():
        node = SensorCheck()
        try:
            result = node.measure()
            print(json.dumps(result, indent=2, allow_nan=False))
            return int(bool(result['issues']))
        finally:
            node.destroy_node()
