"""Negative tests for the installed node in a private, local ROS domain."""

import os
import resource
import struct
import subprocess
import tempfile
import time
import unittest
from pathlib import Path

import rclpy
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_path
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, PointCloud2, PointField


class IngressTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        os.environ.update(ROS_DOMAIN_ID="93", ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST")
        resource.setrlimit(resource.RLIMIT_CORE, (0, 0))
        rclpy.init()
        cls.node = rclpy.create_node("fast_livo_ingress_test")
        cls.info = cls.node.create_publisher(
            CameraInfo, "/test/info", qos_profile_sensor_data
        )
        cls.cloud = cls.node.create_publisher(
            PointCloud2, "/test/points", qos_profile_sensor_data
        )

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def setUp(self):
        config = get_package_share_path("fast_livo") / "config/xt32_d455.yaml"
        self.data = yaml.safe_load(config.read_text())
        self.params = self.data["/**"]["ros__parameters"]
        self.params["common"].update(
            camera_info_topic="/test/info",
            lid_topic="/test/points",
            img_topic="/test/rgb",
            imu_topic="/test/imu",
        )

    def expect_failure(self, message, *, stream=False, stale=False):
        exe = Path(get_package_prefix("fast_livo")) / "lib/fast_livo/fastlivo_mapping"
        with tempfile.NamedTemporaryFile(mode="w", suffix=".yaml") as params:
            yaml.safe_dump(self.data, params)
            params.flush()
            proc = subprocess.Popen(
                [str(exe), "--ros-args", "--params-file", params.name],
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                text=True,
            )
            try:
                deadline = time.monotonic() + 10
                while stream and proc.poll() is None and time.monotonic() < deadline:
                    info = CameraInfo(
                        width=640,
                        height=480,
                        distortion_model="plumb_bob",
                        k=[386.0, 0.0, 320.0, 0.0, 386.0, 240.0, 0.0, 0.0, 1.0],
                        d=[0.0] * 5,
                    )
                    info.header.frame_id = "camera_color_optical_frame"
                    info.header.stamp = self.node.get_clock().now().to_msg()
                    self.info.publish(info)
                    scan = PointCloud2(
                        width=1000, height=1, point_step=26, row_step=26000
                    )
                    scan.header.frame_id = "hesai_lidar"
                    scan.header.stamp = self.node.get_clock().now().to_msg()
                    if stale:
                        scan.header.stamp.sec -= 5
                    scan.fields = [
                        PointField(name=name, offset=offset, datatype=kind, count=1)
                        for name, offset, kind in zip(
                            ["x", "y", "z", "intensity", "ring", "timestamp"],
                            [0, 4, 8, 12, 16, 18],
                            [7, 7, 7, 7, 4, 8],
                        )
                    ]
                    point = struct.pack(
                        "<ffffHd",
                        float("nan"),
                        0.0,
                        0.0,
                        1.0,
                        0,
                        scan.header.stamp.sec + scan.header.stamp.nanosec * 1e-9,
                    )
                    scan.data = point * scan.width
                    self.cloud.publish(scan)
                    rclpy.spin_once(self.node, timeout_sec=0.05)
                output = proc.communicate(timeout=6)[0]
            finally:
                if proc.poll() is None:
                    proc.kill()
                    proc.wait()
            self.assertNotEqual(proc.returncode, 0)
            self.assertIn(message, output)

    def test_missing_rotation(self):
        del self.params["extrin_calib"]["Rcl"]
        self.expect_failure("Expected two 3x3 rotations")

    def test_missing_imu_offset(self):
        del self.params["time_offset"]["imu_time_offset"]
        self.expect_failure("time_offset.imu_time_offset")

    def test_stale_scan(self):
        self.expect_failure("Stale or malformed XT32", stream=True, stale=True)

    def test_nonfinite_point(self):
        self.expect_failure("Invalid XT32 point", stream=True)


if __name__ == "__main__":
    unittest.main()
