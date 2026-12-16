"""Generate a deterministic room and a test trajectory with XT32 and D455 streams."""

import argparse
from pathlib import Path
import cv2
import numpy as np
import rosbag2_py as bag
import yaml
from builtin_interfaces.msg import Time
from rclpy.serialization import serialize_message
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image, Imu, PointCloud2, PointField

parser = argparse.ArgumentParser(description=__doc__)
profiles = parser.add_mutually_exclusive_group()
profiles.add_argument("--stress", action="store_true")
profiles.add_argument("--slow", action="store_true")
args = parser.parse_args()
stress = args.stress
base = Path(__file__).resolve().parent
if Path("motion").exists() or Path("truth.npz").exists():
    raise FileExistsError("Use a new output directory for each simulation")
info = yaml.safe_load((base / "synthetic_camera.yaml").read_text())
params = yaml.safe_load(
    (base.parent / "src/fast_livo/config/xt32_d455.yaml").read_text()
)["/**"]["ros__parameters"]
extr = params["extrin_calib"]
LI = np.array(extr["extrinsic_R"]).reshape(3, 3)
t = np.array(extr["extrinsic_T"])
ic = info["imu_from_color"]
IC = Rotation.from_quat(ic[3:]).as_matrix()
if stress:
    LI = Rotation.from_euler("xyz", [0.45, -0.30, 0.15], degrees=True).as_matrix() @ LI
    t = t + np.array([0.014, -0.015, 0.008])
rng = np.random.default_rng(617 if stress else 516)
period = 0.005
times = np.arange(-20, 4021) * period
u = np.clip((times - 4.0) / 12.0, 0, 1) * np.pi
s = np.sin(u) ** 2
if stress:
    xyz = np.c_[1.4 * s * np.sin(2 * u), 2.7 * s, 0.32 * s * np.cos(7 * u)]
    angles = (
        s[:, None]
        * np.c_[0.35 * np.sin(12 * u), 0.5 * np.cos(9 * u), 2.8 * np.sin(10 * u)]
    )
elif args.slow:
    # Smooth 1 s ramps around a 10 s constant-speed segment, total 0.22 m.
    def ramp(x):
        u = np.clip(x, 0, 1)
        return u**3 - u**4 / 2 + np.maximum(x - 1, 0)

    xyz = np.zeros((times.size, 3))
    xyz[:, 0] = 0.02 * (ramp(times - 4) - ramp(times - 15))
    angles = np.zeros_like(xyz)
else:
    xyz = np.c_[1.1 * s * np.sin(2 * u), 2.7 * s, 0.22 * s * np.cos(5 * u)]
    angles = (
        s[:, None]
        * np.c_[0.35 * np.sin(12 * u), 0.5 * np.cos(9 * u), 2.1 * np.sin(8 * u)]
    )
R = Rotation.from_euler("xyz", angles) * Rotation.from_euler("x", -np.pi / 2)
W = R.as_matrix()
gyro = (R[:-2].inv() * R[2:]).as_rotvec() / (2 * period)
acc = R[1:-1].inv().apply(np.diff(xyz, n=2, axis=0) / period**2 + [0, 0, 9.81])
np.savez("truth.npz", times=times, xyz=xyz, q=R.as_quat())
K = np.array(info["K"]).reshape(3, 3)
D = np.array(info["D"])
v, u = np.mgrid[:480, :640]
pixels = cv2.undistortPoints(np.c_[u.ravel(), v.ravel()].astype("f"), K, D)
camera = np.c_[pixels.reshape(-1, 2), np.ones(v.size, dtype="f")]
info_msg = CameraInfo(
    height=480, width=640, distortion_model="plumb_bob", k=info["K"], d=info["D"]
)
info_msg.header.frame_id = info["frames"]["rgb"]
img = Image(height=480, width=640, encoding="rgb8", step=1920)
img.header.frame_id = info_msg.header.frame_id
im = Imu()
im.header.frame_id = info["frames"]["imu"]
cols = 600
a, z = np.meshgrid(
    np.pi / 2 - np.arange(cols) * 2 * np.pi / cols,
    np.deg2rad(np.arange(15, -17, -1)),
    indexing="ij",
)
rays = np.stack([np.cos(z) * np.cos(a), np.cos(z) * np.sin(a), np.sin(z)], axis=2)
p = np.zeros(
    (cols, 32),
    dtype=[(k, "<f4") for k in ["x", "y", "z", "intensity"]]
    + [("ring", "<u2"), ("timestamp", "<f8")],
)
p["ring"] = np.arange(32)
p["intensity"] = 30
pc = PointCloud2(
    height=1, width=cols * 32, point_step=26, row_step=26 * cols * 32, is_dense=True
)
pc.header.frame_id = "hesai_lidar"
pc.fields = [
    PointField(name=k, offset=o, datatype=d, count=1)
    for k, o, d in zip(p.dtype.names, [0, 4, 8, 12, 16, 18], [7, 7, 7, 7, 4, 8])
]
w = bag.SequentialWriter()
w.open(
    bag.StorageOptions(uri="motion", storage_id="mcap"), bag.ConverterOptions("", "")
)
topics = [
    "/lidar_points",
    "/camera/camera/imu",
    "/camera/camera/color/image_raw",
    "/camera/camera/color/camera_info",
]
for j, ty in enumerate(["PointCloud2", "Imu", "Image", "CameraInfo"]):
    w.create_topic(
        bag.TopicMetadata(
            id=j + 1,
            name=topics[j],
            type="sensor_msgs/msg/" + ty,
            serialization_format="cdr",
        )
    )


def write(j, m, t, delay=0):
    ns = int(round((1000 + t) * 1e9))
    m.header.stamp = Time(sec=ns // 10**9, nanosec=ns % 10**9)
    w.write(topics[j], serialize_message(m), ns + int(delay * 1e9))


def hit(o, d):
    with np.errstate(divide="ignore"):
        return np.min(
            np.where(
                d == 0,
                np.inf,
                (
                    np.where(
                        d > 0,
                        np.array([3.0, 4.8, 1.45], "f"),
                        np.array([-2.4, -2.2, -1.1], "f"),
                    )
                    - o
                )
                / d,
            ),
            axis=-1,
        )


tex = cv2.GaussianBlur(rng.integers(0, 256, (1024, 1024), dtype="uint8"), (5, 5), 1)
for i in range(200):
    start = 20 + i * 20
    for j in range(20):
        k = start + j
        im.angular_velocity.x, im.angular_velocity.y, im.angular_velocity.z = (
            gyro[k - 1] + [-0.0049, -0.005, 0.0032] + rng.normal(0, 0.003, 3)
        )
        im.linear_acceleration.x, im.linear_acceleration.y, im.linear_acceleration.z = (
            acc[k - 1] + rng.normal(0, 0.015, 3)
        )
        write(1, im, times[k] + (0.0037 if stress else 0.00554058))
        if j in [1, 8, 15]:
            o = (xyz[k] + W[k] @ ic[:3]).astype("f")
            d = camera @ (W[k] @ IC).T.astype("f")
            world = o + hit(o, d)[:, None] * d
            assert np.isfinite(world).all()
            a, b, c = world.T
            gray = cv2.remap(
                tex,
                ((a + 0.71 * b) * 96 + 500).reshape(480, 640),
                ((c + 0.4 * b) * 96 + 500).reshape(480, 640),
                cv2.INTER_LINEAR,
                borderMode=cv2.BORDER_WRAP,
            )
            if stress and 7 < times[k] < 8.5:
                gray[:] = 127
            img.data = cv2.cvtColor(gray, cv2.COLOR_GRAY2RGB).tobytes()
            write(3, info_msg, times[k] + (0.004 if stress else 0), 0.016)
            write(2, img, times[k] + (0.004 if stress else 0), 0.016)
    idx = start + np.arange(cols) * 20 // cols
    f = (np.arange(cols) * 20 / cols % 1)[:, None, None]
    ws = W[idx] * (1 - f) + W[idx + 1] * f
    dirs = rays @ (ws @ LI).transpose(0, 2, 1)
    origin = (xyz[idx] + ws @ t)[:, None, :]
    distances = hit(origin, dirs) + rng.normal(
        0, 0.012 if stress else (0.003 if args.slow else 0.008), (cols, 32)
    )
    pts = rays * distances[:, :, None]
    assert np.isfinite(pts).all()
    p["x"], p["y"], p["z"] = pts.transpose(2, 0, 1)
    p["timestamp"] = 1000 + i * 0.1 + np.arange(cols)[:, None] * 0.1 / cols
    pc.data = p.tobytes()
    write(0, pc, i * 0.1, 0.101)
w.close()
print("max gyro", np.max(np.linalg.norm(gyro, axis=1)))
