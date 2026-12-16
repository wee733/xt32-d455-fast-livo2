"""Convert Koide's result to candidate FAST-LIVO2 transforms. Never broadcast."""
import json
from pathlib import Path

import numpy as np
import rclpy
import yaml


def transform(values):
    pose = np.asarray(values, dtype=float)
    if pose.shape != (7,) or not np.isfinite(pose).all():
        raise ValueError('Expected a finite translation and quaternion')
    x, y, z, w = pose[3:]
    if abs(np.linalg.norm(pose[3:]) - 1) > 1e-5:
        raise ValueError('Invalid quaternion norm')
    cross = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    out = np.eye(4)
    out[:3, :3] += 2 * (w * cross + cross @ cross)
    out[:3, 3] = pose[:3]
    return out


def extrinsics(lidar_from_color, imu_from_color):
    cl = np.linalg.inv(transform(lidar_from_color))
    il = transform(imu_from_color) @ cl
    return {'Rcl': cl[:3, :3].flatten().tolist(), 'Pcl': cl[:3, 3].tolist(),
            'extrinsic_R': il[:3, :3].flatten().tolist(), 'extrinsic_T': il[:3, 3].tolist()}


def main():
    rclpy.init()
    try:
        node = rclpy.create_node('export_candidate')
        root = Path(node.declare_parameter('directory', 'calibration').value)
        node.destroy_node()
        result = json.loads((root / 'processed/calib.json').read_text())
        names = result['meta']['bag_names']
        if not names:
            raise ValueError('No calibration scenes')
        scenes = [json.loads((root / 'reports' / (s + '.json')).read_text()) for s in names]
        for s in scenes:
            for key in ('imu_from_color', 'K', 'D', 'frames'):
                if s[key] != scenes[0][key]:
                    raise ValueError(f'Inconsistent camera or frames: {key}')
        params = extrinsics(result['results']['T_lidar_camera'], scenes[0]['imu_from_color'])
        path = root / 'candidate.yaml'
        with path.open('x') as f:
            f.write('# UNVERIFIED spatial candidate only. No time calibration.\n')
            yaml.safe_dump({'extrin_calib': params}, f, sort_keys=False)
        print(path)
    finally:
        rclpy.try_shutdown()
